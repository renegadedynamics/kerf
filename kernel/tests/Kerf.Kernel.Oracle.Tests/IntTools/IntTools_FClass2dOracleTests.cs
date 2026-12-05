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
                    myMismatches.Add($"{aWhat}: port Init throws {Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType())}");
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
            }, theRandom, () => [myMismatches]);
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
        // Known items (decision 5006): each diverges from the recording at the native call named, for its cause, and is
        // passed over to where the recording's item ends; the items after it are compared as before. Each lists by hash
        // its differences and its outcome (the port's results it notes, and where it diverges and stops), so that a
        // changed result of the port's fails
        Tape.KnownItem("Ball.brep face 16", 12209, new Tape.TapePoint(12368, 57387, 2670697159, 2606, 7272), KnownCauses.BoxesPastTheKnots,
            // Ball.brep face 16: diverges at step 12209, native call gp_Pnt2d..ctor(double,double) with other arguments;
            // the arguments' running check 68221348
            "07ED971BDD97B5B9",
            // Ball.brep face 16: replayed past its divergence to step 12368, where its body ends; the arguments' running
            // check 02826406
            "E6D253CF7D441DE7");
        Tape.KnownItem("CrankArm.brep face 14", 61390, new Tape.TapePoint(61504, 282999, 3322058664, 12978, 37136), KnownCauses.LooseBoxes,
            // CrankArm.brep face 14: diverges at step 61390, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check BD3A1B12
            "3EDE51A0B580A758",
            // CrankArm.brep face 14: replayed past its divergence to step 61504, where its body ends; the arguments'
            // running check 63549B7C
            "19343E51B9883563");
        Tape.KnownItem("Motor-c.brep face 1", 160608, new Tape.TapePoint(160727, 738564, 3530541726, 33927, 97048), KnownCauses.LooseBoxes,
            // Motor-c.brep face 1: diverges at step 160608, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 7C42A37F
            "2E75282938173ED8",
            // Motor-c.brep face 1: replayed past its divergence to step 160727, where its body ends; the arguments'
            // running check 5F5558D2
            "99D1834591EF6E16");
        Tape.KnownItem("Motor-c.brep face 16", 162753, new Tape.TapePoint(162872, 748413, 545112222, 34380, 98364), KnownCauses.LooseBoxes,
            // Motor-c.brep face 16: diverges at step 162753, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 47765725
            "DFCE0FCA24078B5A",
            // Motor-c.brep face 16: replayed past its divergence to step 162872, where its body ends; the arguments'
            // running check 4672D13E
            "A1D96DD1D18DE5EF");
        Tape.KnownItem("Motor-c.brep face 77", 171580, new Tape.TapePoint(171699, 788944, 928770576, 36243, 103792), KnownCauses.LooseBoxes,
            // Motor-c.brep face 77: diverges at step 171580, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 99F0B19A
            "5C887C4106E96BDB",
            // Motor-c.brep face 77: replayed past its divergence to step 171699, where its body ends; the arguments'
            // running check 69AA375A
            "905109E9CCCC539C");
        Tape.KnownItem("Motor-c.brep face 79", 171834, new Tape.TapePoint(171953, 790110, 4040481590, 36297, 103960), KnownCauses.LooseBoxes,
            // Motor-c.brep face 79: diverges at step 171834, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check DB298097
            "73782A11C5B28562",
            // Motor-c.brep face 79: replayed past its divergence to step 171953, where its body ends; the arguments'
            // running check 2D1FBE39
            "2E6826C7A4028723");
        Tape.KnownItem("Motor-c.brep face 135", 179826, new Tape.TapePoint(179945, 826806, 1646997338, 37985, 108856), KnownCauses.LooseBoxes,
            // Motor-c.brep face 135: diverges at step 179826, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check F57D4B90
            "3F1984FC8640AC97",
            // Motor-c.brep face 135: replayed past its divergence to step 179945, where its body ends; the arguments'
            // running check 3BB612E3
            "1E55C7A3F6FF146B");
        Tape.KnownItem("Motor-c.brep face 138", 180287, new Tape.TapePoint(180406, 828923, 709160526, 38082, 109124), KnownCauses.LooseBoxes,
            // Motor-c.brep face 138: diverges at step 180287, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check B01FC6DF
            "6FCA0FFEE6E81824",
            // Motor-c.brep face 138: replayed past its divergence to step 180406, where its body ends; the arguments'
            // running check 2C4B50F3
            "089C4453DD0C7582");
        Tape.KnownItem("Motor-c.brep face 151", 182178, new Tape.TapePoint(182297, 837606, 960553841, 38481, 110264), KnownCauses.LooseBoxes,
            // Motor-c.brep face 151: diverges at step 182178, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 0E3E5906
            "A96DE1011830D2A5",
            // Motor-c.brep face 151: replayed past its divergence to step 182297, where its body ends; the arguments'
            // running check 3AAA7B4A
            "667A709ADAC7593B");
        Tape.KnownItem("Motor-c.brep face 153", 182472, new Tape.TapePoint(182591, 838956, 2179370924, 38543, 110440), KnownCauses.LooseBoxes,
            // Motor-c.brep face 153: diverges at step 182472, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 3403ED2D
            "49335C515BAA79DE",
            // Motor-c.brep face 153: replayed past its divergence to step 182591, where its body ends; the arguments'
            // running check D5092645
            "3195CFF17B2E4BD9");
        Tape.KnownItem("Top.brep face 254", 236906, new Tape.TapePoint(237065, 1089086, 1873052915, 50025, 143064), KnownCauses.BoxesPastTheKnots,
            // Top.brep face 254: diverges at step 236906, native call gp_Pnt2d..ctor(double,double) with other arguments;
            // the arguments' running check 115D0939
            "0F6270A0C2575B4F",
            // Top.brep face 254: replayed past its divergence to step 237065, where its body ends; the arguments' running
            // check BA54C147
            "36C8E87FD572CD2E");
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
        // Known items (decision 5006): each diverges from the recording at the native call named, for its cause, and is
        // passed over to where the recording's item ends; the items after it are compared as before. Each lists by hash
        // its differences and its outcome (the port's results it notes, and where it diverges and stops), so that a
        // changed result of the port's fails
        Tape.KnownItem("OCC10842-1.brep face 2", 19007, new Tape.TapePoint(19126, 88277, 3144731313, 4120, 12232), KnownCauses.LooseBoxes,
            // OCC10842-1.brep face 2: diverges at step 19007, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 8FED36E7
            "3E1797C0D348A3C9",
            // OCC10842-1.brep face 2: replayed past its divergence to step 19126, where its body ends; the arguments'
            // running check FB22DF56
            "0274D383C23C7220");
        Tape.KnownItem("buc60703d.brep face 0", 48563, new Tape.TapePoint(48722, 223849, 3100980134, 10532, 30264), KnownCauses.BoxesPastTheKnots,
            // buc60703d.brep face 0: diverges at step 48563, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 49A38E97
            "62897331629E0734",
            // buc60703d.brep face 0: replayed past its divergence to step 48722, where its body ends; the arguments'
            // running check 83CE63DE
            "5CE2538F76F5F5CB");
        Tape.KnownItem("bug22634_tool.brep face 2", 56535, new Tape.TapePoint(56654, 260179, 4042240573, 12258, 35404), KnownCauses.LooseBoxes,
            // bug22634_tool.brep face 2: diverges at step 56535, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 183DB06D
            "C143D8E291432AB9",
            // bug22634_tool.brep face 2: replayed past its divergence to step 56654, where its body ends; the arguments'
            // running check C2AEA6B9
            "5E052588A07BB05C");
        Tape.KnownItem("bug22634_tool.brep face 4", 56789, new Tape.TapePoint(56908, 261345, 4159143987, 12312, 35572), KnownCauses.LooseBoxes,
            // bug22634_tool.brep face 4: diverges at step 56789, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 0F3DD044
            "D2EA5CA4F484AACC",
            // bug22634_tool.brep face 4: replayed past its divergence to step 56908, where its body ends; the arguments'
            // running check 0F734778
            "81A86A6B09B90AD9");
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 5", 65233, new Tape.TapePoint(65352, 299867, 2810860277, 14278, 40504), KnownCauses.LooseBoxes,
            // bug25813_hlr-fillet2-tcl-f.brep face 5: diverges at step 65233, native call gp_Pnt2d..ctor(double,double)
            // with other arguments; the arguments' running check EC65904E
            "E0FE36CE53E323F4",
            // bug25813_hlr-fillet2-tcl-f.brep face 5: replayed past its divergence to step 65352, where its body ends; the
            // arguments' running check 436F09EF
            "719E26E64692644D");
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 7", 65487, new Tape.TapePoint(65606, 301033, 893606829, 14332, 40672), KnownCauses.LooseBoxes,
            // bug25813_hlr-fillet2-tcl-f.brep face 7: diverges at step 65487, native call gp_Pnt2d..ctor(double,double)
            // with other arguments; the arguments' running check EC77115A
            "352B8B80D729D4FA",
            // bug25813_hlr-fillet2-tcl-f.brep face 7: replayed past its divergence to step 65606, where its body ends; the
            // arguments' running check 13EBDFDD
            "8612979600B82DCF");
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 15", 66623, new Tape.TapePoint(66742, 306249, 825021561, 14572, 41376), KnownCauses.LooseBoxes,
            // bug25813_hlr-fillet2-tcl-f.brep face 15: diverges at step 66623, native call gp_Pnt2d..ctor(double,double)
            // with other arguments; the arguments' running check EFCA5652
            "8AEA965AB94BCDA4",
            // bug25813_hlr-fillet2-tcl-f.brep face 15: replayed past its divergence to step 66742, where its body ends;
            // the arguments' running check 3796DF40
            "FC4075AD7A15B547");
        Tape.KnownItem("bug25813_hlr-fillet2-tcl-f.brep face 17", 66877, new Tape.TapePoint(66996, 307415, 3516972755, 14626, 41544), KnownCauses.LooseBoxes,
            // bug25813_hlr-fillet2-tcl-f.brep face 17: diverges at step 66877, native call gp_Pnt2d..ctor(double,double)
            // with other arguments; the arguments' running check 5DFD3A2F
            "BBEB126D9F4CCA12",
            // bug25813_hlr-fillet2-tcl-f.brep face 17: replayed past its divergence to step 66996, where its body ends;
            // the arguments' running check 6A13CAFA
            "A1A6E60F933E9704");
        Tape.KnownItem("bug28377_problemface.brep face 0", 82593, new Tape.TapePoint(82712, 379425, 376883399, 18030, 51196), KnownCauses.LooseBoxes,
            // bug28377_problemface.brep face 0: diverges at step 82593, native call gp_Pnt2d..ctor(double,double) with
            // other arguments; the arguments' running check 4B8A3D5A
            "80F0E7F6547053A5",
            // bug28377_problemface.brep face 0: replayed past its divergence to step 82712, where its body ends; the
            // arguments' running check 729C0B73
            "230FC03851112164");
        Tape.KnownItem("bug28745_case6_cut.brep face 2", 92868, new Tape.TapePoint(92987, 426566, 3957906174, 20227, 57932), KnownCauses.LooseBoxes,
            // bug28745_case6_cut.brep face 2: diverges at step 92868, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 8F605C97
            "614FAF37EAE732CD",
            // bug28745_case6_cut.brep face 2: replayed past its divergence to step 92987, where its body ends; the
            // arguments' running check 648939EB
            "1490017E2BCE7A92");
        Tape.KnownItem("bug28913_face.brep face 0", 95190, new Tape.TapePoint(95309, 437220, 2641063770, 20721, 59332), KnownCauses.LooseBoxes,
            // bug28913_face.brep face 0: diverges at step 95190, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 92E169D9
            "09426A3A969BC979",
            // bug28913_face.brep face 0: replayed past its divergence to step 95309, where its body ends; the arguments'
            // running check E5B2CE45
            "659D883224D540B3");
        Tape.KnownItem("bug28913_face.brep face 4", 95698, new Tape.TapePoint(95817, 439552, 1743772886, 20829, 59668), KnownCauses.LooseBoxes,
            // bug28913_face.brep face 4: diverges at step 95698, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 37B1A57B
            "16EA448AF4705FA3",
            // bug28913_face.brep face 4: replayed past its divergence to step 95817, where its body ends; the arguments'
            // running check D70E9347
            "9A28409A8184BB23");
        Tape.KnownItem("bug31023.brep face 10", 117045, new Tape.TapePoint(117164, 537479, 3730263142, 25395, 73412), KnownCauses.LooseBoxes,
            // bug31023.brep face 10: diverges at step 117045, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 14E82DC3
            "82FE796447249BA2",
            // bug31023.brep face 10: replayed past its divergence to step 117164, where its body ends; the arguments'
            // running check F88D687D
            "D9B4FF4C7C558F4E");
        Tape.KnownItem("bug32557.brep face 0", 125905, new Tape.TapePoint(126064, 578287, 3100915937, 27302, 78752), KnownCauses.BoxesPastTheKnots,
            // bug32557.brep face 0: diverges at step 125905, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 14FFDFB1
            "703200283D6CAD80",
            // bug32557.brep face 0: replayed past its divergence to step 126064, where its body ends; the arguments'
            // running check 2418472A
            "62290754939A6458");
        Tape.KnownItem("bug32988.brep face 0", 127315, new Tape.TapePoint(127419, 584472, 375597269, 27607, 79608), KnownCauses.BoxesPastTheKnots,
            // bug32988.brep face 0: diverges at step 127315, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 8DBAAFCC
            "399431C2C34DD605",
            // bug32988.brep face 0: replayed past its divergence to step 127419, where its body ends; the arguments'
            // running check D6AA0846
            "889507BA03F090A7");
        Tape.KnownItem("shading_175.brep face 1", 153939, new Tape.TapePoint(154058, 706459, 833379072, 33398, 95916), KnownCauses.LooseBoxes,
            // shading_175.brep face 1: diverges at step 153939, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check EE194CE0
            "897846E019998C97",
            // shading_175.brep face 1: replayed past its divergence to step 154058, where its body ends; the arguments'
            // running check A5013A43
            "5A11ED466DB098FC");
        Tape.KnownItem("shading_175.brep face 3", 154193, new Tape.TapePoint(154312, 707625, 3176674773, 33452, 96084), KnownCauses.LooseBoxes,
            // shading_175.brep face 3: diverges at step 154193, native call gp_Pnt2d..ctor(double,double) with other
            // arguments; the arguments' running check 37849064
            "A0ED190278735FCC",
            // shading_175.brep face 3: replayed past its divergence to step 154312, where its body ends; the arguments'
            // running check FC69DF99
            "2BDB4FDBBDCBB8B8");
        Tape.KnownItem("shading_wrongshape_017.brep face 0", 154325, new Tape.TapePoint(154444, 708227, 2047175137, 33482, 96168), KnownCauses.LooseBoxes,
            // shading_wrongshape_017.brep face 0: diverges at step 154325, native call gp_Pnt2d..ctor(double,double) with
            // other arguments; the arguments' running check 759600BA
            "9C5E154476A6CE8C",
            // shading_wrongshape_017.brep face 0: replayed past its divergence to step 154444, where its body ends; the
            // arguments' running check 74F25702
            "1030A7BAABE27926");
        Tape.KnownItem("shading_wrongshape_017.brep face 8", 155461, new Tape.TapePoint(155580, 713443, 1212221300, 33722, 96864), KnownCauses.LooseBoxes,
            // shading_wrongshape_017.brep face 8: diverges at step 155461, native call gp_Pnt2d..ctor(double,double) with
            // other arguments; the arguments' running check 92185B60
            "BE46AAA7A1196E9C",
            // shading_wrongshape_017.brep face 8: replayed past its divergence to step 155580, where its body ends; the
            // arguments' running check B504BA3F
            "03B9CB66A9354E0C");
        foreach (string aFile in aFiles)
        {
            CompareFile(aFile, aRandom, 60);
        }
        ReportAndCheck("test dataset", aFiles.Length);
    }
}
