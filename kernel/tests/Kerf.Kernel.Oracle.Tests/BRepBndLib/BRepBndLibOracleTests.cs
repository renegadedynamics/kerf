// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BRepBndLib against native OCCT on all the random scenes of <see cref="ClassificationScenes"/> (with meshed boxes
/// and mesh-only tetrahedra): Add with and without triangulations, AddClose, AddOptimal with its two flags, and AddOBB
/// with its three flags (the point path, DiTO, on planar, linear and meshed shapes; the inertia path, through
/// BRepGProp, on the others), each into a void box and into a box already holding something. The boxes are compared
/// value by value: void and open flags, bounds and gap; the oriented boxes' centre, axes, half sizes and flags.
/// </summary>
public class BRepBndLibOracleTests(ITestOutputHelper output)
{
    private const int Scenes = 120;

    [Fact]
    public void Boxes_match_native_OCCT()
    {
        var anOracle = new Oracle(output, 20261102);
        // Known differences from native's recording, each listed (decision 5006): decision 12601's loose boxes (41aa2c690): an analytic face's box encloses its arcs, where OCCT's falls short of a tilted torus
        anOracle.Known("decision 12601's loose boxes (41aa2c690): an analytic face's box encloses its arcs, where OCCT's falls short of a tilted torus",
            "scene 55 (natural surface) Add(True) Xmin: native -15.36625189920916, port -15.409820844280317 (relative difference 2.84E-003)",
            "scene 55 (natural surface) Add(True) Xmax: native -8.701167073783836, port -8.65759812871268 (relative difference 5.01E-003)",
            "scene 55 (natural surface) Add(True) Ymin: native -10.502221889266773, port -10.521637362058703 (relative difference 1.85E-003)",
            "scene 55 (natural surface) Add(True) Ymax: native -0.5419099266529369, port -0.5224944538610056 (relative difference 1.94E-002)",
            "scene 55 (natural surface) Add(True) Zmin: native -5.653827240872391, port -5.719195579962423 (relative difference 1.16E-002)",
            "scene 55 (natural surface) Add(True) Zmax: native 2.6714351565614463, port 2.736803495651478 (relative difference 2.45E-002)",
            "scene 55 (natural surface) Add(False) Xmin: native -15.36625189920916, port -15.409820844280317 (relative difference 2.84E-003)",
            "scene 55 (natural surface) Add(False) Xmax: native -8.701167073783836, port -8.65759812871268 (relative difference 5.01E-003)",
            "scene 55 (natural surface) Add(False) Ymin: native -10.502221889266773, port -10.521637362058703 (relative difference 1.85E-003)",
            "scene 55 (natural surface) Add(False) Ymax: native -0.5419099266529369, port -0.5224944538610056 (relative difference 1.94E-002)",
            "scene 55 (natural surface) Add(False) Zmin: native -5.653827240872391, port -5.719195579962423 (relative difference 1.16E-002)",
            "scene 55 (natural surface) Add(False) Zmax: native 2.6714351565614463, port 2.736803495651478 (relative difference 2.45E-002)",
            "scene 55 (natural surface) AddOBB(True, False, True) XHSize: native 3.3325424127126624, port 3.3761113577838184 (relative difference 1.31E-002)",
            "scene 55 (natural surface) AddOBB(True, False, True) YHSize: native 4.980155981306918, port 4.999571454098849 (relative difference 3.90E-003)",
            "scene 55 (natural surface) AddOBB(True, False, True) ZHSize: native 4.162631198716919, port 4.227999537806951 (relative difference 1.57E-002)",
            "scene 55 (natural surface) AddOBB(True, False, False) XHSize: native 3.3325424127126624, port 3.3761113577838184 (relative difference 1.31E-002)",
            "scene 55 (natural surface) AddOBB(True, False, False) YHSize: native 4.980155981306918, port 4.999571454098849 (relative difference 3.90E-003)",
            "scene 55 (natural surface) AddOBB(True, False, False) ZHSize: native 4.162631198716919, port 4.227999537806951 (relative difference 1.57E-002)",
            "scene 55 (natural surface) AddOBB(False, False, True) XHSize: native 3.3325424127126624, port 3.3761113577838184 (relative difference 1.31E-002)",
            "scene 55 (natural surface) AddOBB(False, False, True) YHSize: native 4.980155981306918, port 4.999571454098849 (relative difference 3.90E-003)",
            "scene 55 (natural surface) AddOBB(False, False, True) ZHSize: native 4.162631198716919, port 4.227999537806951 (relative difference 1.57E-002)",
            "scene 55 (natural surface) AddOBB(False, False, False) XHSize: native 3.3325424127126624, port 3.3761113577838184 (relative difference 1.31E-002)",
            "scene 55 (natural surface) AddOBB(False, False, False) YHSize: native 4.980155981306918, port 4.999571454098849 (relative difference 3.90E-003)",
            "scene 55 (natural surface) AddOBB(False, False, False) ZHSize: native 4.162631198716919, port 4.227999537806951 (relative difference 1.57E-002)",
            "scene 55 (natural surface) Box Xmin: native -15.36625189920916, port -15.409820844280317 (relative difference 2.84E-003)",
            "scene 55 (natural surface) Box Xmax: native -8.701167073783836, port -8.65759812871268 (relative difference 5.01E-003)",
            "scene 55 (natural surface) Box Ymin: native -10.502221889266773, port -10.521637362058703 (relative difference 1.85E-003)",
            "scene 55 (natural surface) Box Ymax: native -0.5419099266529369, port -0.5224944538610056 (relative difference 1.94E-002)",
            "scene 55 (natural surface) Box Zmin: native -5.653827240872391, port -5.719195579962423 (relative difference 1.16E-002)",
            "scene 55 (natural surface) Box Zmax: native 2.6714351565614463, port 2.736803495651478 (relative difference 2.45E-002)",
            "scene 55 (natural surface) OBB XHSize: native 3.3325424127126624, port 3.3761113577838184 (relative difference 1.31E-002)",
            "scene 55 (natural surface) OBB YHSize: native 4.980155981306918, port 4.999571454098849 (relative difference 3.90E-003)",
            "scene 55 (natural surface) OBB ZHSize: native 4.162631198716919, port 4.227999537806951 (relative difference 1.57E-002)",
            "scene 65 (natural surface) Add(True) Xmax: native 1.397868249362835, port 1.5564286236453457 (relative difference 1.13E-001)",
            "scene 65 (natural surface) Add(True) Ymax: native 8.216102208704394, port 8.29356807260791 (relative difference 9.43E-003)",
            "scene 65 (natural surface) Add(True) Zmax: native 3.57522005068571, port 3.7534442161387997 (relative difference 4.98E-002)",
            "scene 65 (natural surface) Add(False) Xmax: native 1.397868249362835, port 1.5564286236453457 (relative difference 1.13E-001)",
            "scene 65 (natural surface) Add(False) Ymax: native 8.216102208704394, port 8.29356807260791 (relative difference 9.43E-003)",
            "scene 65 (natural surface) Add(False) Zmax: native 3.57522005068571, port 3.7534442161387997 (relative difference 4.98E-002)",
            "scene 65 (natural surface) AddOBB(True, False, True) Center[1]: native -12.350886510456803, port -12.219846398977808 (relative difference 1.06E-002)",
            "scene 65 (natural surface) AddOBB(True, False, True) Center[2]: native -10.488307392000145, port -10.415025170752509 (relative difference 6.99E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) Center[3]: native -10.777804239834284, port -10.754028685991724 (relative difference 2.21E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) XDirection[1]: native -0.9177722118673807, port -0.9194772870751884 (relative difference 1.71E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) XDirection[2]: native 0.29571560212417314, port 0.2923006247489437 (relative difference 3.41E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) XDirection[3]: native 0.26504046820135485, port 0.2629103712755144 (relative difference 2.13E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) YDirection[1]: native -0.3971072488938671, port -0.39314312731224443 (relative difference 3.96E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) YDirection[2]: native -0.6834414707895005, port -0.6836283449540815 (relative difference 1.87E-004)",
            "scene 65 (natural surface) AddOBB(True, False, True) YDirection[3]: native -0.612546805461451, port -0.6148908581386551 (relative difference 2.34E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) ZDirection[2]: native -0.6674279276936366, port -0.6687395836547442 (relative difference 1.31E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) ZDirection[3]: native 0.7446743995428995, port 0.7434967177152025 (relative difference 1.18E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) XHSize: native 7.8380196283139805, port 8.030419528685425 (relative difference 2.45E-002)",
            "scene 65 (natural surface) AddOBB(True, False, True) YHSize: native 27.03499856401183, port 27.12628494269955 (relative difference 3.38E-003)",
            "scene 65 (natural surface) AddOBB(True, False, True) ZHSize: native 5.505290472144573, port 5.693844508425837 (relative difference 3.42E-002)",
            "scene 65 (natural surface) AddOBB(True, False, False) Center[1]: native -12.350886510456803, port -12.219846398977808 (relative difference 1.06E-002)",
            "scene 65 (natural surface) AddOBB(True, False, False) Center[2]: native -10.488307392000145, port -10.415025170752509 (relative difference 6.99E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) Center[3]: native -10.777804239834284, port -10.754028685991724 (relative difference 2.21E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) XDirection[1]: native -0.9177722118673807, port -0.9194772870751884 (relative difference 1.71E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) XDirection[2]: native 0.29571560212417314, port 0.2923006247489437 (relative difference 3.41E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) XDirection[3]: native 0.26504046820135485, port 0.2629103712755144 (relative difference 2.13E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) YDirection[1]: native -0.3971072488938671, port -0.39314312731224443 (relative difference 3.96E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) YDirection[2]: native -0.6834414707895005, port -0.6836283449540815 (relative difference 1.87E-004)",
            "scene 65 (natural surface) AddOBB(True, False, False) YDirection[3]: native -0.612546805461451, port -0.6148908581386551 (relative difference 2.34E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) ZDirection[2]: native -0.6674279276936366, port -0.6687395836547442 (relative difference 1.31E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) ZDirection[3]: native 0.7446743995428995, port 0.7434967177152025 (relative difference 1.18E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) XHSize: native 7.8380196283139805, port 8.030419528685425 (relative difference 2.45E-002)",
            "scene 65 (natural surface) AddOBB(True, False, False) YHSize: native 27.03499856401183, port 27.12628494269955 (relative difference 3.38E-003)",
            "scene 65 (natural surface) AddOBB(True, False, False) ZHSize: native 5.505290472144573, port 5.693844508425837 (relative difference 3.42E-002)",
            "scene 65 (natural surface) AddOBB(False, False, True) Center[1]: native -12.350886510456803, port -12.219846398977808 (relative difference 1.06E-002)",
            "scene 65 (natural surface) AddOBB(False, False, True) Center[2]: native -10.488307392000145, port -10.415025170752509 (relative difference 6.99E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) Center[3]: native -10.777804239834284, port -10.754028685991724 (relative difference 2.21E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) XDirection[1]: native -0.9177722118673807, port -0.9194772870751884 (relative difference 1.71E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) XDirection[2]: native 0.29571560212417314, port 0.2923006247489437 (relative difference 3.41E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) XDirection[3]: native 0.26504046820135485, port 0.2629103712755144 (relative difference 2.13E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) YDirection[1]: native -0.3971072488938671, port -0.39314312731224443 (relative difference 3.96E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) YDirection[2]: native -0.6834414707895005, port -0.6836283449540815 (relative difference 1.87E-004)",
            "scene 65 (natural surface) AddOBB(False, False, True) YDirection[3]: native -0.612546805461451, port -0.6148908581386551 (relative difference 2.34E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) ZDirection[2]: native -0.6674279276936366, port -0.6687395836547442 (relative difference 1.31E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) ZDirection[3]: native 0.7446743995428995, port 0.7434967177152025 (relative difference 1.18E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) XHSize: native 7.8380196283139805, port 8.030419528685425 (relative difference 2.45E-002)",
            "scene 65 (natural surface) AddOBB(False, False, True) YHSize: native 27.03499856401183, port 27.12628494269955 (relative difference 3.38E-003)",
            "scene 65 (natural surface) AddOBB(False, False, True) ZHSize: native 5.505290472144573, port 5.693844508425837 (relative difference 3.42E-002)",
            "scene 65 (natural surface) AddOBB(False, False, False) Center[1]: native -12.350886510456803, port -12.219846398977808 (relative difference 1.06E-002)",
            "scene 65 (natural surface) AddOBB(False, False, False) Center[2]: native -10.488307392000145, port -10.415025170752509 (relative difference 6.99E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) Center[3]: native -10.777804239834284, port -10.754028685991724 (relative difference 2.21E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) XDirection[1]: native -0.9177722118673807, port -0.9194772870751884 (relative difference 1.71E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) XDirection[2]: native 0.29571560212417314, port 0.2923006247489437 (relative difference 3.41E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) XDirection[3]: native 0.26504046820135485, port 0.2629103712755144 (relative difference 2.13E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) YDirection[1]: native -0.3971072488938671, port -0.39314312731224443 (relative difference 3.96E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) YDirection[2]: native -0.6834414707895005, port -0.6836283449540815 (relative difference 1.87E-004)",
            "scene 65 (natural surface) AddOBB(False, False, False) YDirection[3]: native -0.612546805461451, port -0.6148908581386551 (relative difference 2.34E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) ZDirection[2]: native -0.6674279276936366, port -0.6687395836547442 (relative difference 1.31E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) ZDirection[3]: native 0.7446743995428995, port 0.7434967177152025 (relative difference 1.18E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) XHSize: native 7.8380196283139805, port 8.030419528685425 (relative difference 2.45E-002)",
            "scene 65 (natural surface) AddOBB(False, False, False) YHSize: native 27.03499856401183, port 27.12628494269955 (relative difference 3.38E-003)",
            "scene 65 (natural surface) AddOBB(False, False, False) ZHSize: native 5.505290472144573, port 5.693844508425837 (relative difference 3.42E-002)",
            "scene 65 (natural surface) Box Xmin: native -9.141809970750014, port -9.300370345032524 (relative difference 1.73E-002)",
            "scene 65 (natural surface) Box Xmax: native 1.397868249362835, port 1.5564286236453457 (relative difference 1.13E-001)",
            "scene 65 (natural surface) Box Ymin: native -2.7226160597036957, port -2.800081923607213 (relative difference 2.85E-002)",
            "scene 65 (natural surface) Box Ymax: native 8.216102208704394, port 8.29356807260791 (relative difference 9.43E-003)",
            "scene 65 (natural surface) Box Zmin: native -1.4065208028445937, port -1.5847449682976833 (relative difference 1.27E-001)",
            "scene 65 (natural surface) Box Zmax: native 3.57522005068571, port 3.7534442161387997 (relative difference 4.98E-002)",
            "scene 65 (natural surface) OBB XHSize: native 5.269839110056425, port 5.428399484338935 (relative difference 3.01E-002)",
            "scene 65 (natural surface) OBB YHSize: native 5.469359134204044, port 5.546824998107561 (relative difference 1.42E-002)",
            "scene 65 (natural surface) OBB ZHSize: native 2.490870426765152, port 2.6690945922182414 (relative difference 7.16E-002)");
        int aCalls = 0;
        for (int aScene = 0; aScene < Scenes; aScene++)
        {
            Twin<N.TopoDS_Shape, Shape> aShape = ClassificationScenes.Scene(anOracle, aScene);
            string aWhat = $"scene {aScene} ({ClassificationScenes.Name(aScene)})";
            bool aStartFull = anOracle.Bool();
            Point3D aMin = new(anOracle.Real(-30, 0), anOracle.Real(-30, 0), anOracle.Real(-30, 0));
            Point3D aMax = new(aMin.X + anOracle.Real(0, 5), aMin.Y + anOracle.Real(0, 5), aMin.Z + anOracle.Real(0, 5));

            (N.Bnd_Box, Box) Start()
            {
                if (!aStartFull)
                {
                    return (new N.Bnd_Box(), new Box());
                }

                using var aNMin = Oracle.ToNative(aMin);
                using var aNMax = Oracle.ToNative(aMax);
                return (new N.Bnd_Box(aNMin, aNMax), new Box(aMin, aMax));
            }

            foreach (bool aUseTri in new[] { true, false })
            {
                (N.Bnd_Box aNB, Box aPB) = Start();
                using (aNB)
                {
                    N.BRepBndLib.Add(aShape.N, aNB, aUseTri);
                    Bounds.Add(aShape.P, ref aPB, aUseTri);
                    SameBox(anOracle, aNB, aPB, $"{aWhat} Add({aUseTri})");
                    aCalls++;
                }
            }

            {
                (N.Bnd_Box aNB, Box aPB) = Start();
                using (aNB)
                {
                    N.BRepBndLib.AddClose(aShape.N, aNB);
                    Bounds.AddClose(aShape.P, ref aPB);
                    SameBox(anOracle, aNB, aPB, $"{aWhat} AddClose");
                    aCalls++;
                }
            }

            foreach (bool aUseTri in new[] { true, false })
            {
                foreach (bool aUseTol in new[] { true, false })
                {
                    (N.Bnd_Box aNB, Box aPB) = Start();
                    using (aNB)
                    {
                        N.BRepBndLib.AddOptimal(aShape.N, aNB, aUseTri, aUseTol);
                        Bounds.AddOptimal(aShape.P, ref aPB, aUseTri, aUseTol);
                        // Not compared: native's can be smaller than the shape, and adds the tolerance it was told not to
                        // (decisions 1777, 1779). BRepBndLibTests checks the port's against what it should be.
                        anOracle.NotComparing = true;
                        SameBox(anOracle, aNB, aPB, $"{aWhat} AddOptimal({aUseTri}, {aUseTol})");
                        anOracle.NotComparing = false;
                        aCalls++;
                    }
                }
            }

            foreach (bool aUseTri in new[] { true, false })
            {
                foreach (bool anOptimal in new[] { true, false })
                {
                    foreach (bool aUseTol in new[] { true, false })
                    {
                        N.Bnd_OBB aNO;
                        Obb aPO;
                        if (aStartFull)
                        {
                            using var aNC = Oracle.ToNative(aMin);
                            using var aNX = new N.gp_Dir(1, 0, 0);
                            using var aNY = new N.gp_Dir(0, 1, 0);
                            using var aNZ = new N.gp_Dir(0, 0, 1);
                            aNO = new N.Bnd_OBB(aNC, aNX, aNY, aNZ, 1.0, 2.0, 0.5);
                            aPO = new Obb(aMin, new Direction3D(1, 0, 0), new Direction3D(0, 1, 0), new Direction3D(0, 0, 1), 1.0, 2.0, 0.5);
                        }
                        else
                        {
                            aNO = new N.Bnd_OBB();
                            aPO = new Obb();
                        }

                        using (aNO)
                        {
                            N.BRepBndLib.AddOBB(aShape.N, aNO, aUseTri, anOptimal, aUseTol);
                            Bounds.AddOBB(aShape.P, ref aPO, aUseTri, anOptimal, aUseTol);
                            anOracle.NotComparing = anOptimal; // an optimal box inside: decisions 1777 and 1779
                            SameOBB(anOracle, aNO, aPO, $"{aWhat} AddOBB({aUseTri}, {anOptimal}, {aUseTol})");
                            anOracle.NotComparing = false;
                            aCalls++;
                        }
                    }
                }
            }

            // the functional forms
            {
                using var aNB = new N.Bnd_Box();
                N.BRepBndLib.Add(aShape.N, aNB);
                SameBox(anOracle, aNB, Bounds.Box(aShape.P), $"{aWhat} Box");
                using var aNO = new N.Bnd_OBB();
                N.BRepBndLib.AddOBB(aShape.N, aNO);
                SameOBB(anOracle, aNO, Bounds.OBB(aShape.P), $"{aWhat} OBB");
            }
        }

        output.WriteLine($"{Scenes} scenes: {aCalls} BRepBndLib calls");
        anOracle.Report("BRepBndLib (Add, AddClose, AddOptimal, AddOBB)");
    }

    private static void SameBox(Oracle theO, N.Bnd_Box theN, in Box theP, string theWhat)
    {
        theO.Same(theN.IsVoid(), theP.IsVoid, theWhat + " IsVoid");
        if (theN.IsVoid())
        {
            return;
        }

        theO.Same(theN.IsOpenXmin(), theP.IsOpenXmin, theWhat + " IsOpenXmin");
        theO.Same(theN.IsOpenXmax(), theP.IsOpenXmax, theWhat + " IsOpenXmax");
        theO.Same(theN.IsOpenYmin(), theP.IsOpenYmin, theWhat + " IsOpenYmin");
        theO.Same(theN.IsOpenYmax(), theP.IsOpenYmax, theWhat + " IsOpenYmax");
        theO.Same(theN.IsOpenZmin(), theP.IsOpenZmin, theWhat + " IsOpenZmin");
        theO.Same(theN.IsOpenZmax(), theP.IsOpenZmax, theWhat + " IsOpenZmax");
        theO.Same(theN.GetXMin(), theP.GetXMin(), theWhat + " Xmin");
        theO.Same(theN.GetXMax(), theP.GetXMax(), theWhat + " Xmax");
        theO.Same(theN.GetYMin(), theP.GetYMin(), theWhat + " Ymin");
        theO.Same(theN.GetYMax(), theP.GetYMax(), theWhat + " Ymax");
        theO.Same(theN.GetZMin(), theP.GetZMin(), theWhat + " Zmin");
        theO.Same(theN.GetZMax(), theP.GetZMax(), theWhat + " Zmax");
        theO.Same(theN.GetGap(), theP.GetGap(), theWhat + " Gap");
    }

    private static void SameOBB(Oracle theO, N.Bnd_OBB theN, in Obb theP, string theWhat)
    {
        theO.Same(theN.IsVoid(), theP.IsVoid, theWhat + " IsVoid");
        if (theN.IsVoid())
        {
            return;
        }

        theO.Same(theN.IsAABox(), theP.IsAABox, theWhat + " IsAABox");
        using (N.gp_XYZ aC = theN.Center())
        {
            theO.Same(new Xyz(aC.X(), aC.Y(), aC.Z()), theP.Center(), theWhat + " Center");
        }

        using (N.gp_XYZ aX = theN.XDirection())
        {
            theO.Same(new Xyz(aX.X(), aX.Y(), aX.Z()), theP.XDirection(), theWhat + " XDirection");
        }

        using (N.gp_XYZ aY = theN.YDirection())
        {
            theO.Same(new Xyz(aY.X(), aY.Y(), aY.Z()), theP.YDirection(), theWhat + " YDirection");
        }

        using (N.gp_XYZ aZ = theN.ZDirection())
        {
            theO.Same(new Xyz(aZ.X(), aZ.Y(), aZ.Z()), theP.ZDirection(), theWhat + " ZDirection");
        }

        theO.Same(theN.XHSize(), theP.XHSize(), theWhat + " XHSize");
        theO.Same(theN.YHSize(), theP.YHSize(), theWhat + " YHSize");
        theO.Same(theN.ZHSize(), theP.ZHSize(), theWhat + " ZHSize");
    }
}
