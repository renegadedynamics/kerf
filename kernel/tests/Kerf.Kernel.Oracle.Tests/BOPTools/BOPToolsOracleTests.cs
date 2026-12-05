// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Reflection;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeType;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BOPTools_AlgoTools and IntTools_Context against native OCCT, through the classes the binding has (BOPTools and the
/// context aren't bound): <c>BOPTools_AlgoTools.ComputeState(point, solid, tol, context)</c> against a native
/// BRepClass3d_SolidClassifier, and the context's cached projectors (<c>ProjPS</c>, <c>ProjPC</c>) against native
/// GeomAPI_ProjectPointOnSurf and GeomAPI_ProjectPointOnCurve initialised as IntTools_Context initialises them.
/// </summary>
/// <remarks>
/// Both sides read the same brep files of data/occ and explore them in the same order. ComputeState is the context's
/// solid classifier's <c>Perform(P, tol)</c>; the native classifier is also made once per solid and reused, in the same
/// order of points, so both carry the same call history (the solid classifier's state between calls, decision 723).
/// Projections are compared bit for bit: the number of points, the lower distance and its parameters.
/// </remarks>
public class BOPToolsOracleTests(ITestOutputHelper output)
{
    private const int MaxFacesPerFile = 80;
    private const int PointsPerFace = 6;

    private static string Metadata(string theKey)
        => typeof(BOPToolsOracleTests).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
                                      .Single(a => a.Key == theKey).Value.InThisCheckout()!;

    private readonly List<string> myMismatches = [];
    private int myComparisons;

    private void Same(double theNative, double thePort, string theWhat)
    {
        myComparisons++;
        if (BitConverter.DoubleToInt64Bits(theNative) != BitConverter.DoubleToInt64Bits(thePort))
        {
            myMismatches.Add($"{theWhat}: native {theNative:R}, port {thePort:R}");
        }
    }

    private static IEnumerable<string> Files() =>
        Directory.GetFiles(Path.Combine(Metadata("OcctSourceDir"), "data", "occ"), "*.brep").Order(StringComparer.Ordinal);

    private static (N.TopoDS_Shape N, Shape P)? Read(string theFile)
    {
        var aNShape = new N.TopoDS_Shape();
        using (var aBuilder = new N.BRep_Builder())
        {
            if (!N.BRepTools.Read(aNShape, theFile, aBuilder))
            {
                return null;
            }
        }
        if (!BrepTools.Read(out Shape aPShape, theFile))
        {
            return null;
        }
        return (aNShape, aPShape);
    }

    [Fact]
    public void ComputeState_of_points_matches_the_native_solid_classifier()
    {
        var aRnd = new Random(64401);
        int aSolids = 0, aPoints = 0;
        int[] aStates = new int[4];
        foreach (string aFile in Files())
        {
            if (Read(aFile) is not { } aShapes)
            {
                continue;
            }
            var aNExp = new N.TopExp_Explorer(aShapes.N, N.TopAbs_ShapeEnum.TopAbs_SOLID);
            var aPExp = new Explorer(aShapes.P, ShapeType.Solid);
            int iS = 0;
            for (; aNExp.More() && iS < 4; aNExp.Next(), aPExp.Next(), iS++)
            {
                Assert.True(aPExp.More());
                Solid aPS = ShapeCasts.Solid(aPExp.Current());
                using var aNC = new N.BRepClass3d_SolidClassifier(aNExp.Current());
                var aCtx = new IntersectionContext();
                Box aBox = new();
                Bounds.Add(aPS, ref aBox);
                if (aBox.IsVoid)
                {
                    continue;
                }
                aBox.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                aSolids++;
                // random points in and around the box, and points on and near the solid's vertices
                var aPnts = new List<Point3D>();
                for (int i = 0; i < 80; i++)
                {
                    aPnts.Add(new Point3D(x0 + (x1 - x0) * (1.2 * aRnd.NextDouble() - 0.1),
                                         y0 + (y1 - y0) * (1.2 * aRnd.NextDouble() - 0.1),
                                         z0 + (z1 - z0) * (1.2 * aRnd.NextDouble() - 0.1)));
                }
                int iV = 0;
                for (var aVExp = new Explorer(aPS, ShapeType.Vertex); aVExp.More() && iV < 20; aVExp.Next(), iV++)
                {
                    Point3D aV = Tool.Pnt(ShapeCasts.Vertex(aVExp.Current()));
                    double d = 1e-3 * (x1 - x0) * aRnd.NextDouble();
                    aPnts.Add(new Point3D(aV.X + d, aV.Y - d, aV.Z + d));
                }
                foreach (Point3D aP in aPnts)
                {
                    double aTol = aRnd.Next(2) == 0 ? 1e-7 : 1e-4;
                    Containment aState = AlgoTools.ComputeState(aP, aPS, aTol, aCtx);
                    using N.gp_Pnt aNP = Oracle.ToNative(aP);
                    aNC.Perform(aNP, aTol);
                    aStates[(int)aState]++;
                    aPoints++;
                    Same((int)aNC.State(), (int)aState, $"{Path.GetFileName(aFile)} solid {iS} at ({aP.X:R}, {aP.Y:R}, {aP.Z:R}) tol {aTol}");
                }
            }
        }
        output.WriteLine($"ComputeState: {aSolids} solids, {aPoints} points, {myMismatches.Count} mismatches; "
                         + $"IN {aStates[0]}, OUT {aStates[1]}, ON {aStates[2]}, UNKNOWN {aStates[3]}");
        foreach (string aM in myMismatches.Take(30))
        {
            output.WriteLine(aM);
        }
        Assert.Empty(myMismatches);
    }

    [Fact]
    public void Context_projectors_match_native_projectors_initialised_alike()
    {
        var aRnd = new CountedRandom(64402);
        // Known items (decision 5006): each diverges from the recording at the native call named, for its cause, and is
        // passed over to where the recording's item ends; the items after it are compared as before. Each lists by hash
        // its differences and its outcome (the port's results it notes, and where it diverges and stops), so that a
        // changed result of the port's fails
        Tape.KnownItem("Ball.brep face 16", 8233, new Tape.TapePoint(8280, 61514, 3343966972, 1687, 5280), KnownCauses.BoxesPastTheKnots,
            // Ball.brep face 16 point 0 LowerDistance: native 0, port 9.930136612989092E-16
            "4B4B9F12F9A65DA4",
            // Ball.brep face 16 point 0 U: native 2.5261342647166374, port 2.5261342647166343
            "E5EE3EC4E2344EA2",
            // Ball.brep face 16 point 1 LowerDistance: native 2.9907055566759476E-05, port 2.990705556510493E-05
            "9B8CFE350A342C6C",
            // Ball.brep face 16 point 1 U: native 0.32487223869359755, port 0.3248722386935939
            "73E506CD14871721",
            // Ball.brep face 16 point 1 V: native 1.0578117289627778, port 1.0578117289627782
            "CE1D27C55CCC15F5",
            // Ball.brep face 16 point 2 LowerDistance: native 8.881784197001252E-16, port 0
            "F33AB6DB2809236B",
            // Ball.brep face 16 point 2 U: native 0.776618317540396, port 0.7766183175403928
            "16D19B2B0DED702E",
            // Ball.brep face 16 point 4 LowerDistance: native 1.9531947283869628E-05, port 1.953194728060107E-05
            "03D6A8DF4E052B2F",
            // Ball.brep face 16 point 4 U: native 1.2878526701576822, port 1.2878526701576793
            "93E847AE4BB2FED8",
            // Ball.brep face 16 point 5 U: native 4.761959546249386, port 4.761959546249385
            "0A35AC6CE1C2B090",
            // Ball.brep face 16: diverges at step 8233, native call gp_Pnt..ctor(double,double,double) with other
            // arguments; the arguments' running check 78E08432
            "F8EB45894F8BC8F5",
            // Ball.brep face 16: replayed past its divergence to step 8280, where its body ends; the arguments' running
            // check 36669D15
            "00F8700D5635A198");
        Tape.KnownItem("CrankArm.brep face 14", 20546, new Tape.TapePoint(20577, 148717, 3482964281, 4320, 13440), KnownCauses.LooseBoxes,
            // CrankArm.brep face 14 point 2 V: native -13605.06961376276, port -13605.069613762758
            "C1315BB73DCD5AFF",
            // CrankArm.brep face 14: diverges at step 20546, native call gp_Pnt..ctor(double,double,double) with other
            // arguments; the arguments' running check 4B8CF355
            "608F44B4010A6703",
            // CrankArm.brep face 14: replayed past its divergence to step 20577, where its body ends; the arguments'
            // running check 91514BA9
            "D3F922574D598732");
        Tape.KnownItem("Motor-c.brep face 1", 89840, new Tape.TapePoint(89887, 639441, 4158893268, 19230, 59568), KnownCauses.LooseBoxes,
            // Motor-c.brep face 1 point 0 V: native -16.624226662356556, port -16.624226662356506
            "8C34DCF6F6D5D170",
            // Motor-c.brep face 1 point 1 V: native -25.61106392033879, port -25.611063920338786
            "0878A70BEE5CC560",
            // Motor-c.brep face 1 point 2 V: native -7.514417422261201, port -7.514417422261098
            "898D1F1BF81B1404",
            // Motor-c.brep face 1 point 3 V: native -2.145488126808793, port -2.145488126808658
            "BC36C1D1A8B12D81",
            // Motor-c.brep face 1 point 4 V: native -16.78283272935785, port -16.782832729357796
            "30F7F867454D4F2D",
            // Motor-c.brep face 1 point 5 V: native -23.05592278908022, port -23.055922789080203
            "471A669830103B90",
            // Motor-c.brep face 1: diverges at step 89840, native call gp_Pnt..ctor(double,double,double) with other
            // arguments; the arguments' running check 254094AA
            "0588A0C905CF3716",
            // Motor-c.brep face 1: replayed past its divergence to step 89887, where its body ends; the arguments' running
            // check D43DF49C
            "DE68FF3CBDF03DC3");
        Tape.KnownItem("Motor-c.brep face 16", 90752, new Tape.TapePoint(90799, 646285, 98687966, 19395, 60108), KnownCauses.LooseBoxes,
            // Motor-c.brep face 16 point 0 V: native -19.18990976974519, port -19.18990976974512
            "A1C772668A788E24",
            // Motor-c.brep face 16 point 1 V: native -10.37251269932149, port -10.372512699321359
            "6333FB58FE7D1EE1",
            // Motor-c.brep face 16 point 2 V: native -14.810454874106956, port -14.810454874106856
            "01AE69FF3C743E84",
            // Motor-c.brep face 16 point 3 V: native -25.042456516428, port -25.042456516427972
            "FB146F48B0D44412",
            // Motor-c.brep face 16 point 4 V: native -17.996630401566033, port -17.996630401565955
            "A4D710B7E64EF2C0",
            // Motor-c.brep face 16 point 5 V: native -10.961011830975938, port -10.96101183097581
            "75B2F946BE965772",
            // Motor-c.brep face 16: diverges at step 90752, native call gp_Pnt..ctor(double,double,double) with other
            // arguments; the arguments' running check 80E117F7
            "B1430CA26829828D",
            // Motor-c.brep face 16: replayed past its divergence to step 90799, where its body ends; the arguments'
            // running check F9E5CA3D
            "97B39A3828E581C3");
        Tape.KnownItem("Motor-c.brep face 77", 94470, new Tape.TapePoint(94517, 674243, 3079117464, 20066, 62304), KnownCauses.LooseBoxes,
            // Motor-c.brep face 77 point 0 V: native -0.1556922325425747, port -0.15569223254257558
            "362FD2B60314791F",
            // Motor-c.brep face 77 point 1 U: native 2.9239089151120794, port 2.9239089151120723
            "59196F2E46443174",
            // Motor-c.brep face 77 point 1 V: native -2.285294581851701, port -2.2852945818517028
            "5A9327F7028A3575",
            // Motor-c.brep face 77 point 2 U: native 0.5389674721202127, port 0.5389674721201985
            "9AEB730125FF5C98",
            // Motor-c.brep face 77 point 2 V: native 0.3466837334363779, port 0.3466837334363775
            "839737DEE5575297",
            // Motor-c.brep face 77 point 3 U: native 3.1765257442240653, port 3.176525744224058
            "597F94C895BD8DCF",
            // Motor-c.brep face 77 point 3 V: native 1.195256618521357, port 1.1952566185213565
            "11A2484836E9DF9D",
            // Motor-c.brep face 77 point 4 V: native 0.3315522527442487, port 0.33155225274424827
            "C4659615B30FB8CC",
            // Motor-c.brep face 77 point 5 U: native 1.5293339307030536, port 1.5293339307030394
            "CBF9BEE230FF07B7",
            // Motor-c.brep face 77 point 5 V: native -2.861853438600524, port -2.8618534386005257
            "0E6CB12378A0FD4D",
            // Motor-c.brep face 77: diverges at step 94470, native call gp_Pnt..ctor(double,double,double) with other
            // arguments; the arguments' running check 8336FA35
            "D4574DC9688E003B",
            // Motor-c.brep face 77: replayed past its divergence to step 94517, where its body ends; the arguments'
            // running check FCE3A93E
            "ACFC7A562F6CF056");
        Tape.KnownItem("Motor-c.brep face 79", 94592, new Tape.TapePoint(94639, 675161, 2304076399, 20088, 62376), KnownCauses.LooseBoxes,
            // Motor-c.brep face 79 point 0 U: native 0.4427858664154911, port 0.442785866415484
            "386723A69E9A65DA",
            // Motor-c.brep face 79 point 2 U: native 0.9961764404664848, port 0.996176440466499
            "CDF1518738F4CC8E",
            // Motor-c.brep face 79 point 3 U: native 0.5743901052625731, port 0.5743901052625802
            "096A7B582708C565",
            // Motor-c.brep face 79 point 5 U: native 0.23774878086417317, port 0.23774878086415896
            "B6830382E1D9C65E",
            // Motor-c.brep face 79: diverges at step 94592, native call gp_Pnt..ctor(double,double,double) with other
            // arguments; the arguments' running check 47D9A6C5
            "A676F52C3627161F",
            // Motor-c.brep face 79: replayed past its divergence to step 94639, where its body ends; the arguments'
            // running check 4D94EB9F
            "53E2E1F65A337993");
        int aFaces = 0, aEdges = 0, aPoints = 0;
        foreach (string aFile in Files())
        {
            if (Read(aFile) is not { } aShapes)
            {
                continue;
            }
            string aName = Path.GetFileName(aFile);
            var aCtx = new IntersectionContext();
            // faces: ProjPS
            var aNExp = new N.TopExp_Explorer(aShapes.N, N.TopAbs_ShapeEnum.TopAbs_FACE);
            var aPExp = new Explorer(aShapes.P, ShapeType.Face);
            for (int iF = 0; aNExp.More() && iF < MaxFacesPerFile; aNExp.Next(), aPExp.Next(), iF++)
            {
                int aFace = iF;
                Tape.Item($"{aName} face {aFace}", () =>
                {
                    Face aPF = ShapeCasts.Face(aPExp.Current());
                    if (Tool.Surface(aPF) is null)
                    {
                        return;
                    }
                    N.TopoDS_Face aNF = N.TopoDS.Face(aNExp.Current());
                    using var aNBAS = new N.BRepAdaptor_Surface(aNF, true);
                    using var aNProj = new N.GeomAPI_ProjectPointOnSurf();
                    aNProj.Init(N.BRep_Tool.Surface(aNF), aNBAS.FirstUParameter(), aNBAS.LastUParameter(),
                                aNBAS.FirstVParameter(), aNBAS.LastVParameter(), 1.0e-12);
                    aNProj.SetExtremaFlag(N.Extrema_ExtFlag.Extrema_ExtFlag_MIN);
                    ProjectPointOnSurface aPProj = aCtx.ProjPS(aPF);
                    aFaces++;
                    BrepTools.UVBounds(aPF, out double u1, out double u2, out double v1, out double v2);
                    Surface aS = Tool.Surface(aPF)!;
                    for (int i = 0; i < PointsPerFace; i++)
                    {
                        Point3D aOn = aS.Value(u1 + (u2 - u1) * aRnd.NextDouble(), v1 + (v2 - v1) * aRnd.NextDouble());
                        double d = aRnd.Next(3) switch { 0 => 0.0, 1 => 1e-4, _ => 0.1 };
                        Point3D aP = new(aOn.X + d * (aRnd.NextDouble() - 0.5), aOn.Y + d * (aRnd.NextDouble() - 0.5),
                                        aOn.Z + d * (aRnd.NextDouble() - 0.5));
                        using N.gp_Pnt aNP = Oracle.ToNative(aP);
                        aNProj.Perform(aNP);
                        aPProj.Perform(aP);
                        aPoints++;
                        string aWhat = $"{aName} face {iF} point {i}";
                        Same(aNProj.IsDone() ? 1 : 0, aPProj.IsDone ? 1 : 0, $"{aWhat} IsDone");
                        Same(aNProj.NbPoints(), aPProj.NbPoints(), $"{aWhat} NbPoints");
                        if (aNProj.IsDone() && aPProj.IsDone && aNProj.NbPoints() > 0 && aPProj.NbPoints() > 0)
                        {
                            Same(aNProj.LowerDistance(), aPProj.LowerDistance(), $"{aWhat} LowerDistance");
                            double nu = 0, nv = 0;
                            aNProj.LowerDistanceParameters(ref nu, ref nv);
                            aPProj.LowerDistanceParameters(out double pu, out double pv);
                            Same(nu, pu, $"{aWhat} U");
                            Same(nv, pv, $"{aWhat} V");
                        }
                    }
                }, aRnd, () => [myMismatches]);
            }
            // edges: ProjPC
            var aNEExp = new N.TopExp_Explorer(aShapes.N, N.TopAbs_ShapeEnum.TopAbs_EDGE);
            var aPEExp = new Explorer(aShapes.P, ShapeType.Edge);
            for (int iE = 0; aNEExp.More() && iE < MaxFacesPerFile; aNEExp.Next(), aPEExp.Next(), iE++)
            {
                int anEdge = iE;
                Tape.Item($"{aName} edge {anEdge}", () =>
                {
                    Edge aPE = ShapeCasts.Edge(aPEExp.Current());
                    Curve3D? aC = Tool.Curve(aPE, out double f, out double l);
                    if (aC is null || Tool.Degenerated(aPE))
                    {
                        return;
                    }
                    N.TopoDS_Edge aNE = N.TopoDS.Edge(aNEExp.Current());
                    double nf = 0, nl = 0;
                    N.Geom_Curve? aNC = N.BRep_Tool.Curve(aNE, ref nf, ref nl);
                    using var aNProj = new N.GeomAPI_ProjectPointOnCurve();
                    aNProj.Init(aNC, nf, nl);
                    ProjectPointOnCurve aPProj = aCtx.ProjPC(aPE);
                    aEdges++;
                    for (int i = 0; i < PointsPerFace; i++)
                    {
                        Point3D aOn = aC.Value(f + (l - f) * (1.2 * aRnd.NextDouble() - 0.1));
                        double d = aRnd.Next(3) switch { 0 => 0.0, 1 => 1e-4, _ => 0.1 };
                        Point3D aP = new(aOn.X + d * (aRnd.NextDouble() - 0.5), aOn.Y + d * (aRnd.NextDouble() - 0.5),
                                        aOn.Z + d * (aRnd.NextDouble() - 0.5));
                        using N.gp_Pnt aNP = Oracle.ToNative(aP);
                        aNProj.Perform(aNP);
                        aPProj.Perform(aP);
                        aPoints++;
                        string aWhat = $"{aName} edge {iE} point {i}";
                        Same(aNProj.NbPoints(), aPProj.NbPoints(), $"{aWhat} NbPoints");
                        if (aNProj.NbPoints() > 0 && aPProj.NbPoints() > 0)
                        {
                            Same(aNProj.LowerDistance(), aPProj.LowerDistance(), $"{aWhat} LowerDistance");
                            Same(aNProj.LowerDistanceParameter(), aPProj.LowerDistanceParameter(), $"{aWhat} parameter");
                        }
                    }
                }, aRnd, () => [myMismatches]);
            }
        }
        output.WriteLine($"Projections: {aFaces} faces, {aEdges} edges, {aPoints} points, {myComparisons} comparisons, "
                         + $"{myMismatches.Count} mismatches");
        foreach (string aM in myMismatches.Take(30))
        {
            output.WriteLine(aM);
        }
        Assert.Empty(myMismatches);
    }
}
