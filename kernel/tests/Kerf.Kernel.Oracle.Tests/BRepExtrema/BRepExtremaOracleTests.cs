// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Extrema;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Text;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeType;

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
            ShapeType[] aTypes = [ShapeType.Vertex, ShapeType.Edge, ShapeType.Face];
            for (int i = 0; i < 3; i++)
            {
                NM[i] = new N.TopTools_IndexedMapOfShape();
                N.TopExp.MapShapes(theN, TwinShapes.ToNative(aTypes[i]), NM[i]);
                PM[i] = new IndexedSet<Shape>(ShapeHasher.Instance);
                Exploration.MapShapes(theP, aTypes[i], PM[i]);
                Assert.Equal(NM[i].Extent(), PM[i].Count);
            }
        }
    }

    private void CompareSupport(Oracle theOracle, N.TopoDS_Shape theN, in Shape theP, Maps theMaps1, Maps theMaps2, string theWhat)
    {
        theOracle.Same((int)theN.ShapeType(), (int)theP.Type, theWhat + " type");
        int aKind = theP.Type switch
        {
            ShapeType.Vertex => 0,
            ShapeType.Edge => 1,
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
            Assert.True(NativeText(theN) == PortText(theP), theWhat + ": the built support differs from native OCCT's");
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

        // a known item's outcome pins the port's answer, which the comparisons below reach only through native's
        // (decision 5006)
        Tape.Outcome("its distance", () => PortAnswer(aPDone, aP));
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

        theOracle.Same(aN.Value(), aP.Value(), aWhat + " Value");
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

    private void Summary(Oracle theOracle, string theWhat)
    {
        output.WriteLine($"{myNbComputations} computations, {myNbSolutions} solutions ({myNbInner} inner); supports: "
                         + $"{mySupportKinds[0]} vertices, {mySupportKinds[1]} on edges, {mySupportKinds[2]} in faces; "
                         + $"{myNbBuiltSupports} built by the algorithm; {myNbRacingInner} multi-threaded inner solutions checked as valid, not compared; "
                         + $"{myNbScaledPairs} pairs with a shape placed with a scale, {myNbScaledDiffer} with an inner solution otherwise than native, as their geometry has it; "
                         + $"{myNbOriginPoints} native points at the origin (intended differences)");
        theOracle.Report(theWhat);
    }

    private static Twin<N.TopoDS_Shape, Shape> Pick(Oracle theOracle, Twin<N.TopoDS_Shape, Shape> theShape, ShapeType theType)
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
        // Known items (decision 5006): each diverges from the recording at the native call named, for its cause, and is
        // passed over to where the recording's item ends; the items after it are compared as before. Each lists by hash
        // its differences and its outcome (the port's results it notes, and where it diverges and stops), so that a
        // changed result of the port's fails
        Tape.KnownItem("pair 17", 6093, new Tape.TapePoint(6092, 27457, 3095896306, 3278, 1759), KnownCauses.DistancePairs,
            // pair 17: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 3.7172670670105963, 1 solutions; 1: (-3.041813606388269 -0.1451608262384796 6.206509572756982) IsInFace, (0
            // 0.7151113699493516 4.250652681279766) IsInFace
            "B4CE482ED6C8B869",
            // pair 17: diverges at step 6093, native call BRepExtrema_DistShapeShape.Value() where the recording has take;
            // the arguments' running check FDD7F8E7
            "B42330AC103111E7",
            // pair 17: replayed past its divergence to step 6092, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // FDD7F8E7
            "B014C3E56FAD2F04");
        Tape.KnownItem("pair 52", 20942, new Tape.TapePoint(20941, 83792, 224227053, 11322, 6807), KnownCauses.DistancePairs,
            // pair 52: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 63.28047843262129, 1 solutions; 1: (-88.36778905905639 19.47164719962225 85.48460367232893) IsInFace,
            // (-52.04737491504863 11.73849829382905 34.24550849032911) IsInFace
            "E32EEA5ADE9029D6",
            // pair 52: diverges at step 20942, native call BRepExtrema_DistShapeShape.Value() where the recording has
            // take; the arguments' running check 54741E62
            "FCA7AA76B7E1A578",
            // pair 52: replayed past its divergence to step 20941, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // 54741E62
            "BA20630AFA6CFD7B");
        Tape.KnownItem("pair 117", 48535, new Tape.TapePoint(48544, 195324, 1772020502, 26063, 16273), KnownCauses.PointJustInside,
            // pair 117: the port's outcome, its distance: Perform True, IsDone True, InnerSolution True, Value 0, 1
            // solutions; 1: (2.126731765223915 -3.2273855982843624 2.8481507729107998) IsVertex, (2.126731765223915
            // -3.2273855982843624 2.8481507729107998) IsVertex
            "04F5DD9DA6DC369B",
            // pair 117: diverges at step 48535, native call TopTools_IndexedMapOfShape.FindIndex(TopoDS_Shape) with other
            // arguments; the arguments' running check CADA4EFD
            "B8E72E52047DF99B",
            // pair 117: the port's outcome, its body then threw: TrueException: pair 117: extruded cylinder / meshed box
            // (shape, point) (deflection 0.001, single-threaded) solution 1 SupportOnShape1 index in shape 1: native 3,
            // port 0
            "FF1EAA5C5C69E8A6",
            // pair 117: replayed past its divergence to step 48536, where its body ends; the arguments' running check
            // 6B5933C9
            "1714AD4F6CEC7DFC");
        Tape.KnownItem("pair 159", 67501, new Tape.TapePoint(67500, 264936, 1272787347, 36314, 22610), KnownCauses.DistancePairs,
            // pair 159: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 27.933992648717886, 1 solutions; 1: (-9.8367617124422 3.9255042633051263 -23.807476958504267) IsInFace,
            // (2.0746503164769927 -4.493603196455954 0.015722624191155887) IsInFace
            "CA18F4EADD71D162",
            // pair 159: diverges at step 67501, native call BRepExtrema_DistShapeShape.Value() where the recording has
            // take; the arguments' running check 419150A9
            "50F184FC94916C38",
            // pair 159: replayed past its divergence to step 67500, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // 419150A9
            "FD0D3CC8BBAA9F91");
        Tape.KnownItem("pair 291", 120930, new Tape.TapePoint(120929, 470559, 3817942847, 65159, 39180), KnownCauses.SearchCredit,
            // pair 291: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 5.223681173251098, 1 solutions; 1: (-3.356903548371878 -4.112116291632942 -5.199004810934395) IsInFace,
            // (-2.9076350323272973 -3.8768467097697297 0) IsInFace
            "F984A1D41B7C01A5",
            // pair 291: diverges at step 120930, native call BRepExtrema_DistShapeShape.Value() where the recording has
            // take; the arguments' running check CA159A15
            "CFE8097CFD426963",
            // pair 291: replayed past its divergence to step 120929, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // CA159A15
            "8A32F0E754E99F31");
        Tape.KnownItem("pair 332", 140651, new Tape.TapePoint(140660, 542150, 2797696787, 75792, 45114), KnownCauses.DistancePairs,
            // pair 332: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 40.22302023656081, 1 solutions; 1: (0 1.3120930735893048 16.762595771701353) IsOnEdge, (-18.37204286988496
            // -0.6398252771808632 -18.966235898111417) IsInFace
            "DE3A5827EF1D93C7",
            // pair 332: diverges at step 140651, native call TopTools_IndexedMapOfShape.FindIndex(TopoDS_Shape) with other
            // arguments; the arguments' running check C5A14885
            "FD6AE22652A8E02C",
            // pair 332: the port's outcome, its body then threw: TrueException: pair 332: box / B-spline face and edge
            // (faces) (deflection 0.001, multi-threaded) solution 1 SupportOnShape1 index in shape 1: native 1, port 4
            "3C426022CD37F91C",
            // pair 332: replayed past its divergence to step 140652, where its body ends; the arguments' running check
            // 2C110B5C
            "94C6772B2B10D06D");
        Tape.KnownItem("pair 431", 185156, new Tape.TapePoint(185155, 710072, 135515537, 99764, 57906), KnownCauses.DistancePairs,
            // pair 431: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 2.6487167872198647, 1 solutions; 1: (2.5669739496880597 3.0209756037908186 0.175856845842717) IsInFace,
            // (2.5669739496880597 3.0209756037908186 -2.4728599413771475) IsInFace
            "C046FA844741BAD8",
            // pair 431: diverges at step 185156, native call BRepExtrema_DistShapeShape.Value() where the recording has
            // take; the arguments' running check 66FC18DE
            "64FA277283D3D844",
            // pair 431: replayed past its divergence to step 185155, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // 66FC18DE
            "4F5434E729363B87");
        Tape.KnownItem("pair 444", 190679, new Tape.TapePoint(190678, 730113, 646061523, 102748, 59238), KnownCauses.DistancePairs,
            // pair 444: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 167.16178612309935, 1 solutions; 1: (-5.78571215336499 -2.6111679728425274 2.9598146148399764) IsInFace,
            // (-10.970040453419225 -136.67605829448303 -96.75372841211588) IsInFace
            "ACFEAE3F7D32B1BE",
            // pair 444: diverges at step 190679, native call BRepExtrema_DistShapeShape.Value() where the recording has
            // take; the arguments' running check 28566C3C
            "B62DC73171E5B8E8",
            // pair 444: replayed past its divergence to step 190678, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // 28566C3C
            "095674E8914F4CCA");
        Tape.KnownItem("pair 455", 196235, new Tape.TapePoint(196234, 750507, 1291964327, 105802, 60581), KnownCauses.DistancePairs,
            // pair 455: the port's outcome, its distance: Perform True, IsDone True, InnerSolution False, Value
            // 1.2007486048959732, 1 solutions; 1: (3.2525755968962153 -3.1277880143883756 4.71919074949223) IsInFace,
            // (3.2525755968962153 -3.1277880143883756 5.9199393543882035) IsInFace
            "12597492F5EE7839",
            // pair 455: diverges at step 196235, native call BRepExtrema_DistShapeShape.Value() where the recording has
            // take; the arguments' running check B271037A
            "A61A8BF7DECD8B3A",
            // pair 455: replayed past its divergence to step 196234, then stops at native call
            // BRepExtrema_DistShapeShape.Value(), past the end of the recording's item; the arguments' running check
            // B271037A
            "12ABCAF8CD89562A");
        // Known differences from native's recording, each listed by its whole text, native's value and the port's (decision
        // 5006), grouped by the decision that made them, bisected on Windows x64
        anOracle.Known("decision 10601 (1f2cd1ea2): a point's distance to a face searched over the whole face, which finds a nearer point than native's sampled search",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) Value: native 310.2104636148911, port 307.8691431429375 (relative difference 7.55E-003)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 ParOnFaceS2 U: native 0.3391060013010353, port -1.4855721617719726 (relative difference 1.82E+000)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 ParOnFaceS2 V: native 2.5914011915608968, port 3.6229602795259375 (relative difference 3.98E-001)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 PointOnShape2.X: native -75.8935860684331, port -76.30171962637695 (relative difference 4.52E-003)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 PointOnShape2.Y: native 71.53583209968029, port 70.03925738450626 (relative difference 1.66E-002)",
            "pair 299: cylinder / B-spline face and edge (edge, face) (deflection 1E-05, single-threaded) solution 1 PointOnShape2.Z: native -90.35957457337219, port -87.83605989179159 (relative difference 2.79E-002)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) Value: native 144.33223247392226, port 143.36373906399393 (relative difference 6.71E-003)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 ParOnFaceS1 U: native 3.8985928299404393, port 4.311781202448429 (relative difference 1.06E-001)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 ParOnFaceS1 V: native 1.4805567167334333, port 0.5992493767375124 (relative difference 5.95E-001)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 PointOnShape1.X: native 36.27391071717306, port 37.752630551410086 (relative difference 2.65E-002)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Y: native -53.918070000860624, port -53.38702597616095 (relative difference 9.53E-003)",
            "pair 324: B-spline face and edge / holed face (faces) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Z: native 55.70249938392199, port 55.49343543417843 (relative difference 3.75E-003)",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) Value: native 40.345360545569804, port 40.22302023656081 (relative difference 3.03E-003)",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.X: native -18.911937975556647, port -18.37204286988496 (relative difference 2.85E-002)",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.Y: native -0.9674487707055701, port -0.6398252771808632 (relative difference 1.73E-002)",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.Z: native -18.862546507828977, port -18.966235898111417 (relative difference 5.48E-003)");
        anOracle.Known(KnownCauses.DistancePairs,
            "pair 17: natural surface / compound of solids (vertex, shape) (deflection 0.012652039244378422, single-threaded) IsDone: native False, port True",
            "pair 17: natural surface / compound of solids (vertex, shape) (deflection 0.012652039244378422, single-threaded) NbSolution: native 0, port 1",
            "pair 17: natural surface / compound of solids (vertex, shape) (deflection 0.012652039244378422, single-threaded) Perform: native False, port True",
            "pair 52: compound of solids / natural surface (faces) (deflection 0.001, single-threaded) IsDone: native False, port True",
            "pair 52: compound of solids / natural surface (faces) (deflection 0.001, single-threaded) NbSolution: native 0, port 1",
            "pair 52: compound of solids / natural surface (faces) (deflection 0.001, single-threaded) Perform: native False, port True",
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
            "pair 159: natural surface / natural surface (edge, infinite plane) (deflection 0.001, multi-threaded) IsDone: native False, port True",
            "pair 159: natural surface / natural surface (edge, infinite plane) (deflection 0.001, multi-threaded) NbSolution: native 0, port 1",
            "pair 159: natural surface / natural surface (edge, infinite plane) (deflection 0.001, multi-threaded) Perform: native False, port True",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) Value: native 6.665894526467618, port 6.095710570263098 (relative difference 8.55E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 ParOnEdgeS1: native -0.43932834724083686, port -0.4429398171898221 (relative difference 3.61E-003)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS2 U: native 2.5138660541334494, port 2.67564196527558 (relative difference 6.44E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS2 V: native -1.1376174805395387, port -0.4789630749921609 (relative difference 5.79E-001)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.X: native 1.6440758663957884, port 1.6659127779255263 (relative difference 1.12E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Y: native 1.9429764610199527, port 1.9163139192878127 (relative difference 1.37E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Z: native 0.530775949898453, port 0.5449200582920195 (relative difference 7.28E-003)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.X: native -1.1295222796127546, port 0.022448420888890652 (relative difference 1.78E-001)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Y: native 3.1498377367350057, port 2.7563336740432605 (relative difference 6.08E-002)",
            "pair 290: B-spline face and edge / natural surface (edges) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Z: native 6.470876035219268, port 6.354487948865983 (relative difference 1.80E-002)",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) solution 1 PointOnShape1.Y: native 0, port 1.3120930735893048 (relative difference 7.83E-002)",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) solution 1 SupportOnShape1 type: native 7, port 6",
            "pair 332: box / B-spline face and edge (faces) (deflection 0.001, multi-threaded) solution 1 SupportTypeShape1: native 0, port 1",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) Value: native 33.35178006586385, port 32.59851047675429 (relative difference 2.26E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 ParOnEdgeS2: native -0.35983609470165023, port -0.3495889563926445 (relative difference 1.02E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS1 U: native 2.909283952875413, port 3.66032655314383 (relative difference 2.58E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 ParOnFaceS1 V: native 0.4458763117541636, port 1.446125531430531 (relative difference 1.00E+000)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.X: native 6.882055664072678, port 7.995574530309161 (relative difference 1.62E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Y: native 3.181572568386438, port 5.159441182501609 (relative difference 2.87E-001)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape1.Z: native 0.2273643049092621, port 0.03768709151067516 (relative difference 2.76E-002)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.X: native 33.128742640167104, port 33.03478712908739 (relative difference 2.84E-003)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Y: native 4.30994865759321, port 4.28068675062757 (relative difference 8.83E-004)",
            "pair 344: B-spline face and edge / B-spline face and edge (shapes) (deflection 1E-07, single-threaded) solution 1 PointOnShape2.Z: native 20.774369530537033, port 20.892626755405825 (relative difference 3.57E-003)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) Value: native 16.472647663569038, port 6.597474396076459 (relative difference 5.99E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS1 U: native 0.8853202408576945, port -1.192049331633397 (relative difference 2.08E+000)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS1 V: native 1.0107473653644674, port -0.1395923013925051 (relative difference 1.14E+000)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS2 U: native 0.10549245124007006, port 1.3744467859455345 (relative difference 1.27E+000)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 ParOnFaceS2 V: native 5.361614013572963, port 1.9634954084936207 (relative difference 6.34E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape1.X: native 7.841367382801576, port 1.1153643397142587 (relative difference 8.58E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape1.Y: native 2.735597340195308, port 1.2631977360394495 (relative difference 1.88E-001)",
            "pair 364: B-spline face and edge / natural surface (faces) (deflection 0.03248922690326135, single-threaded) solution 1 PointOnShape1.Z: native -0.32463630360225293, port 0.19520715222270626 (relative difference 6.63E-002)",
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
            "pair 392: natural surface / natural surface (shapes) (deflection 0.001, multi-threaded) solution 1 PointOnShape2.Z: native 28.697061025969763, port 29.598177518665146 (relative difference 3.14E-002)",
            "pair 431: natural surface / natural surface (edge, infinite plane) (deflection 1E-05, multi-threaded) IsDone: native False, port True",
            "pair 431: natural surface / natural surface (edge, infinite plane) (deflection 1E-05, multi-threaded) NbSolution: native 0, port 1",
            "pair 431: natural surface / natural surface (edge, infinite plane) (deflection 1E-05, multi-threaded) Perform: native False, port True",
            "pair 444: natural surface / box (faces) (deflection 0.003628083765948742, single-threaded) IsDone: native False, port True",
            "pair 444: natural surface / box (faces) (deflection 0.003628083765948742, single-threaded) NbSolution: native 0, port 1",
            "pair 444: natural surface / box (faces) (deflection 0.003628083765948742, single-threaded) Perform: native False, port True",
            "pair 455: box / natural surface (edge, infinite plane) (deflection 1E-07, single-threaded) IsDone: native False, port True",
            "pair 455: box / natural surface (edge, infinite plane) (deflection 1E-07, single-threaded) NbSolution: native 0, port 1",
            "pair 455: box / natural surface (edge, infinite plane) (deflection 1E-07, single-threaded) Perform: native False, port True");
        anOracle.Known(KnownCauses.PointJustInside,
            "pair 117: extruded cylinder / meshed box (shape, point) (deflection 0.001, single-threaded) InnerSolution: native False, port True",
            "pair 117: extruded cylinder / meshed box (shape, point) (deflection 0.001, single-threaded) Value: native 1.000000000139778E-06, port 0 (relative difference 1.00E-006)",
            "pair 117: extruded cylinder / meshed box (shape, point) (deflection 0.001, single-threaded) solution 1 PointOnShape1.Z: native 2.8481517729108, port 2.8481507729107998 (relative difference 3.10E-007)",
            "pair 117: extruded cylinder / meshed box (shape, point) (deflection 0.001, single-threaded) solution 1 SupportOnShape1 type: native 4, port 7",
            "pair 117: extruded cylinder / meshed box (shape, point) (deflection 0.001, single-threaded) solution 1 SupportTypeShape1: native 2, port 0");
        anOracle.Known(KnownCauses.SearchCredit,
            "pair 291: natural surface / revolved cylinder (edge, face) (deflection 1E-07, multi-threaded) IsDone: native False, port True",
            "pair 291: natural surface / revolved cylinder (edge, face) (deflection 1E-07, multi-threaded) NbSolution: native 0, port 1",
            "pair 291: natural surface / revolved cylinder (edge, face) (deflection 1E-07, multi-threaded) Perform: native False, port True");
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
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeType.Vertex), aShape2, aWhat + " (vertex, shape)");
                        break;
                    case 2:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeType.Edge), Pick(anOracle, aShape2, ShapeType.Edge), aWhat + " (edges)");
                        break;
                    case 3:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeType.Edge), Pick(anOracle, aShape2, ShapeType.Face), aWhat + " (edge, face)");
                        break;
                    case 4:
                        Compare(anOracle, Pick(anOracle, aShape1, ShapeType.Face), Pick(anOracle, aShape2, ShapeType.Face), aWhat + " (faces)");
                        break;
                    case 5:
                        // points in and around the first shape: inner solutions for the solids
                        Compare(anOracle, aShape1, PointVertex(aPoints[anOracle.Int(0, aPoints.Count - 1)]), aWhat + " (shape, point)");
                        break;
                    case 6:
                        Compare(anOracle, InfiniteLine(anOracle, aPoints[0]), Pick(anOracle, aShape2, ShapeType.Edge), aWhat + " (infinite line, edge)");
                        break;
                    default:
                        Compare(anOracle, Pick(anOracle, aShape2, ShapeType.Edge), InfinitePlane(aPoints[0]), aWhat + " (edge, infinite plane)");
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
                    Compare(anOracle, Pick(anOracle, aShape1, ShapeType.Edge), Pick(anOracle, aShape2, ShapeType.Face), aWhat + " (edge, face)");
                    break;
                default:
                    Compare(anOracle, Pick(anOracle, aShape1, ShapeType.Face), Pick(anOracle, aShape2, ShapeType.Face), aWhat + " (faces)");
                    break;
            }
        }

        Summary(anOracle, "BRepExtrema_DistShapeShape on native shapes");
    }

    // The port's answer for a pair, every figure to the last digit: a known item's outcome (Tape.Outcome)
    private static string PortAnswer(bool isPerformed, DistanceShapeShape theP)
    {
        var aText = new StringBuilder(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                    $"Perform {isPerformed}, IsDone {theP.IsDone}, InnerSolution {theP.InnerSolution()}"));
        if (!theP.IsDone)
        {
            return aText.ToString();
        }
        aText.Append(System.Globalization.CultureInfo.InvariantCulture, $", Value {theP.Value():R}, {theP.SolutionCount} solutions");
        for (int i = 1; i <= theP.SolutionCount; i++)
        {
            Point3D a1 = theP.PointOnShape1(i), a2 = theP.PointOnShape2(i);
            aText.Append(System.Globalization.CultureInfo.InvariantCulture,
                         $"; {i}: ({a1.X:R} {a1.Y:R} {a1.Z:R}) {theP.SupportTypeShape1(i)}, ({a2.X:R} {a2.Y:R} {a2.Z:R}) {theP.SupportTypeShape2(i)}");
        }
        return aText.ToString();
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
        if (x == 0.0 && y == 0.0 && z == 0.0 && thePort.DistanceTo(new Point3D(0, 0, 0)) > 0.0)
        {
            myNbOriginPoints++;
            return;
        }
        theOracle.Same(x, y, z, thePort, theWhat);
    }

    private int myNbOriginPoints;
}
