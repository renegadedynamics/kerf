// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Reflection;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeType;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// IntTools_FClass2d against native OCCT on every face of the brep files of data/occ: random points in and around each
/// face's UV box, points near its edges' pcurves, and the same points shifted by periods; Perform with and without the
/// periodic adjustment, TestOnRestriction at two tolerances, PerformInfinitePoint and IsHole.
/// </summary>
/// <remarks>
/// Both sides read the same file, and explore its faces in the same order. The points are computed once (with the
/// port's UV bounds and pcurves) and given to both sides as the same doubles. One classifier per face and side is
/// reused for all its points, as IntTools_Context reuses it.
/// </remarks>
public class IntTools_FClass2dOracleTests(ITestOutputHelper output)
{
    private const int MaxFacesPerFile = 400;
    private const int PointsPerFace = 24;

    private static string Metadata(string theKey)
        => typeof(IntTools_FClass2dOracleTests).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
                                                .Single(a => a.Key == theKey).Value.InThisCheckout()!;

    private readonly List<string> myMismatches = [];
    private int myComparisons;

    private void Same(int theNative, int thePort, string theWhat)
    {
        myComparisons++;
        if (Tape.PortOnly(theWhat, thePort, theNative))
        {
            return; // a known item's: compared with its snapshot of the port's state (decision 5006)
        }
        if (theNative != thePort)
        {
            myMismatches.Add($"{theWhat}: native {theNative}, port {thePort}");
        }
    }

    private static IEnumerable<Point2D> Points(CountedRandom theRandom, in Face theF)
    {
        var aList = new List<Point2D>();
        BrepTools.UVBounds(theF, out double u1, out double u2, out double v1, out double v2);
        double du = u2 - u1, dv = v2 - v1;
        var aS = new FaceSurfaceAdaptor(theF, false);
        // In and around the UV box
        for (int i = 0; i < PointsPerFace / 2; i++)
        {
            aList.Add(new Point2D(u1 - 0.2 * du + 1.4 * du * theRandom.NextDouble(), v1 - 0.2 * dv + 1.4 * dv * theRandom.NextDouble()));
        }
        // Near the pcurves, at distances from 0 to 1e-3 of the box
        var anEdges = new List<Edge>();
        for (var anExp = new Explorer(theF, ShapeType.Edge); anExp.More(); anExp.Next())
        {
            anEdges.Add(ShapeCasts.Edge(anExp.Current()));
        }
        for (int i = 0; i < PointsPerFace / 2 && anEdges.Count > 0; i++)
        {
            Edge anE = anEdges[theRandom.Next(anEdges.Count)];
            Curve2D? aC = Tool.CurveOnSurface(anE, theF, out double f, out double l);
            if (aC is null)
            {
                continue;
            }
            Point2D aP = aC.Value(f + (l - f) * theRandom.NextDouble());
            double aScale = theRandom.Next(4) switch { 0 => 0.0, 1 => 1e-9, 2 => 1e-6, _ => 1e-3 };
            aList.Add(new Point2D(aP.X + (theRandom.NextDouble() - 0.5) * aScale * du,
                                   aP.Y + (theRandom.NextDouble() - 0.5) * aScale * dv));
        }
        // Shifted by periods
        int n = aList.Count;
        for (int i = 0; i < n; i += 3)
        {
            double x = aList[i].X, y = aList[i].Y;
            if (aS.IsUPeriodic)
            {
                x += aS.UPeriod() * theRandom.Next(-2, 3);
            }
            if (aS.IsVPeriodic)
            {
                y += aS.VPeriod() * theRandom.Next(-2, 3);
            }
            if (aS.IsUPeriodic || aS.IsVPeriodic)
            {
                aList.Add(new Point2D(x, y));
            }
        }
        return aList;
    }

    private int myFaces, myPoints;
    private readonly int[] myStates = new int[4];

    private void CompareFile(string theFile, CountedRandom theRandom, int theMaxFaces)
    {
        string aName = Path.GetFileName(theFile);
        var aNShape = new N.TopoDS_Shape();
        using (var aBuilder = new N.BRep_Builder())
        {
            if (!N.BRepTools.Read(aNShape, theFile, aBuilder))
            {
                return;
            }
        }
        if (!BrepTools.Read(out Shape aPShape, theFile))
        {
            myMismatches.Add($"{aName}: the port can't read it");
            return;
        }

        var aNExp = new N.TopExp_Explorer(aNShape, N.TopAbs_ShapeEnum.TopAbs_FACE);
        var aPExp = new Explorer(aPShape, ShapeType.Face);
        int iF = 0;
        for (; aNExp.More() && iF < theMaxFaces; aNExp.Next(), aPExp.Next(), iF++)
        {
            int aFace = iF;
            Tape.Item($"{aName} face {aFace}", () =>
            {
                Assert.True(aPExp.More());
                N.TopoDS_Face aNF = N.TopoDS.Face(aNExp.Current());
                Face aPF = ShapeCasts.Face(aPExp.Current());
                if (Tool.Surface(aPF) is null)
                {
                    return; // a face without a surface: neither side can classify on it
                }
                double aTol = Tool.Tolerance(aPF);
                string aWhat = $"{aName} face {iF}";
                FaceClassifier2D aP;
                try
                {
                    aP = new FaceClassifier2D(aPF, aTol);
                }
                catch (Exception e)
                {
                    string aThrown = Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType());
                    if (!Tape.PortOnly($"{aWhat} Init", "throws " + aThrown, "done", false))
                    {
                        myMismatches.Add($"{aWhat}: port Init throws {aThrown}");
                    }
                    return;
                }
                using var aN = new N.IntTools_FClass2d(aNF, aTol);
                myFaces++;
                Same(aN.IsHole() ? 1 : 0, aP.IsHole ? 1 : 0, $"{aWhat} IsHole");
                Same((int)aN.PerformInfinitePoint(), (int)aP.PerformInfinitePoint(), $"{aWhat} PerformInfinitePoint");
                foreach (Point2D aPnt in Points(theRandom, aPF))
                {
                    myPoints++;
                    string aAt = $"{aWhat} at ({aPnt.X:R}, {aPnt.Y:R})";
                    using N.gp_Pnt2d aNPnt = Oracle.ToNative(aPnt);
                    int aState = (int)aP.Perform(aPnt);
                    myStates[aState]++;
                    Same((int)aN.Perform(aNPnt), aState, $"{aAt} Perform");
                    Same((int)aN.Perform(aNPnt, false), (int)aP.Perform(aPnt, false), $"{aAt} Perform without recadre");
                    Same((int)aN.TestOnRestriction(aNPnt, 1e-3), (int)aP.TestOnRestriction(aPnt, 1e-3), $"{aAt} TestOnRestriction 1e-3");
                    Same((int)aN.TestOnRestriction(aNPnt, 1e-7, false), (int)aP.TestOnRestriction(aPnt, 1e-7, false),
                         $"{aAt} TestOnRestriction 1e-7 without recadre");
                }
            }, theRandom);
        }
    }

    private void ReportAndCheck(string theWhat, int theFiles)
    {
        output.WriteLine($"{theWhat}: {theFiles} files, {myFaces} faces, {myPoints} points, {myComparisons} comparisons, "
                         + $"{myMismatches.Count} mismatches; port's Perform states IN {myStates[0]}, OUT {myStates[1]}, "
                         + $"ON {myStates[2]}, UNKNOWN {myStates[3]}");
        foreach (string aM in myMismatches.Take(40))
        {
            output.WriteLine(aM);
        }
        Assert.Empty(myMismatches);
    }

    [Fact]
    public void FClass2d_matches_native_OCCT_on_the_faces_of_data_occ()
    {
        string[] aFiles = Directory.GetFiles(Path.Combine(Metadata("OcctSourceDir"), "data", "occ"), "*.brep")
                                   .Order(StringComparer.Ordinal).ToArray();
        var aRandom = new CountedRandom(64110);
        // Known items (decision 5006): each runs its whole body in port-only mode, every comparison it makes of the port's
        // value with native's made with its snapshot of the port's own value (Recorded/Snapshots), and is passed over to
        // where the recording's item ends; the items after it are compared as before
        Tape.KnownItem("Ball.brep face 16", new Tape.TapePoint(12368, 57387, 2670697159, 2606, 7272), KnownCauses.BoxesPastTheKnots);
        Tape.KnownItem("CrankArm.brep face 14", new Tape.TapePoint(61504, 282999, 3322058664, 12978, 37136), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 1", new Tape.TapePoint(160727, 738564, 3530541726, 33927, 97048), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 16", new Tape.TapePoint(162872, 748413, 545112222, 34380, 98364), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 77", new Tape.TapePoint(171699, 788944, 928770576, 36243, 103792), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 79", new Tape.TapePoint(171953, 790110, 4040481590, 36297, 103960), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 135", new Tape.TapePoint(179945, 826806, 1646997338, 37985, 108856), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 138", new Tape.TapePoint(180406, 828923, 709160526, 38082, 109124), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 151", new Tape.TapePoint(182297, 837606, 960553841, 38481, 110264), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 153", new Tape.TapePoint(182591, 838956, 2179370924, 38543, 110440), KnownCauses.LooseBoxes);
        Tape.KnownItem("Top.brep face 254", new Tape.TapePoint(237065, 1089086, 1873052915, 50025, 143064), KnownCauses.BoxesPastTheKnots);
        foreach (string aFile in aFiles)
        {
            CompareFile(aFile, aRandom, MaxFacesPerFile);
        }
        ReportAndCheck("data/occ", aFiles.Length);
    }

    /// <summary>
    /// Every fourth brep file of OCCT's test dataset under 300 KB (the corpus's inputs, many of them faulty: bad wires,
    /// missing pcurves, degenerated edges), up to 60 faces each.
    /// </summary>
    [Fact]
    public void FClass2d_matches_native_OCCT_on_the_test_dataset()
    {
        string aRoot = Metadata("OcctTestDataDir");
        if (string.IsNullOrEmpty(aRoot) || !Directory.Exists(Path.Combine(aRoot, "brep")))
        {
            output.WriteLine("OcctTestDataDir isn't set: nothing to check");
            return;
        }
        string[] aFiles = Directory.GetFiles(Path.Combine(aRoot, "brep"), "*.brep")
                                   .Where(f => new FileInfo(f).Length < 300_000)
                                   .Order(StringComparer.Ordinal).Where((_, i) => i % 4 == 0).ToArray();
        var aRandom = new CountedRandom(64111);
        // Known items (decision 5006): each runs its whole body in port-only mode, every comparison it makes of the port's
        // value with native's made with its snapshot of the port's own value (Recorded/Snapshots), and is passed over to
        // where the recording's item ends; the items after it are compared as before
        Tape.KnownItem("OCC10842-1.brep face 2", new Tape.TapePoint(19126, 88277, 3144731313, 4120, 12232), KnownCauses.LooseBoxes);
        Tape.KnownItem("buc60703d.brep face 0", new Tape.TapePoint(48722, 223849, 3100980134, 10532, 30264), KnownCauses.BoxesPastTheKnots);
        Tape.KnownItem("bug22634_tool.brep face 2", new Tape.TapePoint(56654, 260179, 4042240573, 12258, 35404), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug22634_tool.brep face 4", new Tape.TapePoint(56908, 261345, 4159143987, 12312, 35572), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 5", new Tape.TapePoint(65352, 299867, 2810860277, 14278, 40504), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 7", new Tape.TapePoint(65606, 301033, 893606829, 14332, 40672), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 15", new Tape.TapePoint(66742, 306249, 825021561, 14572, 41376), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 17", new Tape.TapePoint(66996, 307415, 3516972755, 14626, 41544), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug28377_problemface.brep face 0", new Tape.TapePoint(82712, 379425, 376883399, 18030, 51196), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug28745_case6_cut.brep face 2", new Tape.TapePoint(92987, 426566, 3957906174, 20227, 57932), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug28913_face.brep face 0", new Tape.TapePoint(95309, 437220, 2641063770, 20721, 59332), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug28913_face.brep face 4", new Tape.TapePoint(95817, 439552, 1743772886, 20829, 59668), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug31023.brep face 10", new Tape.TapePoint(117164, 537479, 3730263142, 25395, 73412), KnownCauses.LooseBoxes);
        Tape.KnownItem("bug32557.brep face 0", new Tape.TapePoint(126064, 578287, 3100915937, 27302, 78752), KnownCauses.BoxesPastTheKnots);
        Tape.KnownItem("bug32988.brep face 0", new Tape.TapePoint(127419, 584472, 375597269, 27607, 79608), KnownCauses.BoxesPastTheKnots);
        Tape.KnownItem("shading_175.brep face 1", new Tape.TapePoint(154058, 706459, 833379072, 33398, 95916), KnownCauses.LooseBoxes);
        Tape.KnownItem("shading_175.brep face 3", new Tape.TapePoint(154312, 707625, 3176674773, 33452, 96084), KnownCauses.LooseBoxes);
        Tape.KnownItem("shading_wrongshape_017.brep face 0", new Tape.TapePoint(154444, 708227, 2047175137, 33482, 96168), KnownCauses.LooseBoxes);
        Tape.KnownItem("shading_wrongshape_017.brep face 8", new Tape.TapePoint(155580, 713443, 1212221300, 33722, 96864), KnownCauses.LooseBoxes);
        foreach (string aFile in aFiles)
        {
            CompareFile(aFile, aRandom, 60);
        }
        ReportAndCheck("test dataset", aFiles.Length);
    }
}
