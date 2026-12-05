// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Healing.Custom;
using Kerf.Geometry;
using Kerf.Topology;
using System.Diagnostics;
using Xunit.Abstractions;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// ShapeCustom's package functions (unit 7A) against native OCCT's, which build123d.NET binds: BSplineRestriction
/// (build123d.NET's <c>ToSplines</c>) on primitives and Boolean results, and all six functions (DirectFaces,
/// ScaleShape, ConvertToRevolution, SweptToElementary, ConvertToBSpline, BSplineRestriction) on the heal group's public
/// inputs, data/occ's shapes and generated swept, mirrored and conical shapes. Native OCCT writes each input; both
/// sides read it (the port's frozen, as a caller's), and the results are compared as BRep text, the Free column masked
/// (open question 1), then canonically (decision 581); the port's input is checked unchanged and its result frozen
/// (decision 973).
/// </summary>
/// <remarks>
/// ShapeCustom_RestrictionParameters' setters aren't bound: BSplineRestriction runs with the default parameters here,
/// and with others in the recorded tests (tools/shcustomrec).
/// </remarks>
public class ShapeCustomOracleTests(ITestOutputHelper output)
{
    // Kerf's differences from native's recording, each written down by the hash of its text (KnownDifferences,
    // decision 5006), with its cause
    private static readonly Dictionary<string, string> Known = new(StringComparer.Ordinal)
    {
        ["D31D4A84E470EBD4"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): generated: cone 2 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 31 11  2.2551807494937788 7.2164496600635175e-16  2.2483",
        ["4AAC4E6705312FD1"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): generated: cone of negative semi-angle 3 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 49 17  8.2819153313906515 -3.1086",
        ["F2F39DA1C091305E"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): generated: cylinder 1 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  1.5988963402802567 0  1.5920162730516685 0.385",
        ["EF11D0DA05277CEE"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): generated: mirrored cone 2 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 31 11  2.2551807494937797 -1.1102230246251565e-",
        ["AC8B37906A9F3421"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): generated: torus 5 [ToSplines(3, 0.001, False)]: BRep texts differ at line 15: native \"7 0 0  3 49 17  14.66907541705096 10.25841716133716 8.205940670",
        ["01734F41006B8939"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): heal groups, restriction: BUC60035-revol-105-cut.rle [bsplres]: BRep texts differ at line 46: native \"9 0 0 1 0 8 5 15 14 3 4 -2497.4899999999989 -116",
        ["6956F4EFD7C4222F"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): heal groups, restriction: BUC60035-tab-1093.rle [ToSplines(3, 0.001, False)]: BRep texts differ at line 99: native \"7 0 0  3 4 2  -2645.6399999999999 ",
        ["511E85C8A5E12597"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): heal groups, restriction: MODERN_Cooker_1_opened.brep [ToSplines(3, 0.001, False)]: BRep texts differ at line 77: native \"7 0 0  3 31 11  2.5000000000",
        ["2F79ED14ECA941F3"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone 14 [ToSplines(2, 0.0001, False)]: BRep texts differ at line 8: native \"7 0 0  2 65 33  0.54741174028673467 -1.3877787807814457e-17  0",
        ["6918737947D40BEE"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone 14 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  0.54741174028673467 0  0.54505622199576709 0.131",
        ["9C005E538702BF05"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone 2 [ToSplines(2, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  2 37 19  1.1275425916714186 7.7715611723760958e-16  1.125",
        ["B0EBBDDAB3E1F4F3"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone 2 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  1.1275425916714186 7.7715611723760958e-16  1.1226",
        ["3230782191839E64"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone 8 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 37 13  5.6473324135883747 1.3322676295501878e-15  5.630",
        ["8A5E62DA1F9D8D42"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone 8 [ToSplines(8, 0.001, True)]: BRep texts differ at line 8: native \"7 0 0  6 7 2  5.6473324135883747 1.320771981830969e-15  5.5036346",
        ["640A19A3BA3E1CCE"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone of negative semi-angle 15 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  2.0468797534922518 -1.554",
        ["35304F0395AEE172"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone of negative semi-angle 15 [ToSplines(8, 0.0001, True)]: BRep texts differ at line 8: native \"7 0 0  6 7 2  2.0468797534922518 -1.6298",
        ["2B5E3B44BE80C480"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone of negative semi-angle 3 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 49 17  8.8425899710704599 -4.440",
        ["27B52ECDE5449E78"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone of negative semi-angle 3 [ToSplines(5, 0.0001, False)]: BRep texts differ at line 8: native \"7 0 0  5 21 5  8.8425899710704599 0  8.7",
        ["5BE9654EC4705189"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone of negative semi-angle 9 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 49 17  6.3427555902594523 0  6.3",
        ["8C437CE47E1E6E63"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cone of negative semi-angle 9 [ToSplines(8, 0.01, False)]: BRep texts differ at line 8: native \"7 0 0  6 7 2  6.3427555902594532 9.6954133",
        ["A6751F3507E9B51F"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cylinder 1 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 49 17  9.8735325582667794 -2.2204460492503131e-15  ",
        ["923C3E63D5E8BEB7"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cylinder 1 [ToSplines(3, 0.01, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  9.8735325582667777 -1.3322676295501878e-15  9.",
        ["5299A5304BEAF216"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cylinder 13 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 49 17  6.0082955211439604 -6.2172489379008766e-15 ",
        ["92B3985D2F9881A1"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cylinder 13 [ToSplines(3, 0.001, True)]: BRep texts differ at line 8: native \"7 0 0  3 49 17  6.0082955211439604 -6.2172489379008766e-15  ",
        ["EBC28027BC67486A"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cylinder 7 [ToSplines(1, 0.01, False)]: BRep texts differ at line 8: native \"7 0 0  1 33 33  1.0485396348166005 5.5511151231257827e-17  1.",
        ["6BEF3134257A9842"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: cylinder 7 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  1.0485396348166005 5.5511151231257827e-17  1.",
        ["6E721C4CB057270F"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: mirrored cone 14 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  0.54741174028673356 0  0.54505622199576",
        ["F97F95A82F9A038C"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: mirrored cone 14 [ToSplines(3, 0.01, True)]: BRep texts differ at line 16: native \"7 0 0  3 25 9  5.8595208552943205 -2.6645352591003757e-",
        ["E659AC08C5E23219"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: mirrored cone 2 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 25 9  1.1275425916714181 -5.5511151231257827e-",
        ["4A3F8C7B8C229CB3"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: mirrored cone 8 [ToSplines(3, 0.001, False)]: BRep texts differ at line 8: native \"7 0 0  3 37 13  5.6473324135883702 1.3322676295501878e-",
        ["1011FDBF37A68028"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: mirrored cone 8 [ToSplines(8, 0.0001, False)]: BRep texts differ at line 8: native \"7 0 0  6 7 2  5.6473324135883702 1.3088108875270054e-1",
        ["B8D5E7EA8B4A715C"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: mirrored sphere 10 [ToSplines(3, 0.001, False)]: BRep texts differ at line 15: native \"7 0 0  3 25 9  14.387548194228348 -18.5318203865255",
        ["4F405987DC62F825"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: sphere 10 [ToSplines(2, 0.001, True)]: BRep texts differ at line 15: native \"7 0 0  2 33 17  15.358668022287137 -12.83417780909773 9.90060",
        ["AF4C703F86AC242F"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: sphere 10 [ToSplines(3, 0.001, False)]: BRep texts differ at line 15: native \"7 0 0  3 25 9  15.358668022287141 -12.83417780909773 9.90060",
        ["9BB21920BF195FF8"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: sphere 16 [ToSplines(8, 0.0001, True)]: BRep texts differ at line 15: native \"7 0 0  6 7 2  -5.1371932411655425 12.973956107241175 -16.125",
        ["A270E7483478FD61"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: torus 11 [ToSplines(1, 0.001, True)]: BRep texts differ at line 15: native \"7 0 0  1 513 513  -4.0457983185391058 17.495123951803606 29.25",
        ["E04B8897F11B831A"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: torus 11 [ToSplines(3, 0.001, False)]: BRep texts differ at line 15: native \"7 0 0  3 49 17  -4.0457983185391067 17.495123951803606 29.251",
        ["FB080FB118257B12"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: torus 5 [ToSplines(3, 0.001, False)]: BRep texts differ at line 15: native \"7 0 0  3 49 17  -4.7155380777129619 23.443652193893698 11.0173",
        ["B7EC15347AEE5504"] = "decision 11303, an approximation past its tolerance gives way to the exact form (7eb774e08): primitives: torus 5 [ToSplines(8, 0.0001, False)]: BRep texts differ at line 15: native \"7 0 0  6 7 2  -4.7155380777129619 23.443652193893698 11.01739",
    };

    /// <summary>One operation, on both sides.</summary>
    internal sealed record Op(string Name, Func<N.TopoDS_Shape, N.TopoDS_Shape> Native, Func<Shape, Shape> Port);

    private static N.GeomAbs_Shape NC(Continuity theShape) => (N.GeomAbs_Shape)(int)theShape;

    /// <summary>BSplineRestriction with the default restriction parameters, as build123d.NET's ToSplines calls it.</summary>
    internal static Op ToSplines(int theDegree, double theTolerance, bool theNurbs)
        => BSplineRestriction($"ToSplines({theDegree}, {theTolerance}, {theNurbs})", theTolerance, theTolerance, theDegree, 1,
                              Continuity.C0, Continuity.C0, true, !theNurbs);

    internal static Op BSplineRestriction(string theName, double theTol3d, double theTol2d, int theMaxDegree, int theMaxNbSegment,
                                          Continuity theCont3d, Continuity theCont2d, bool theDegree, bool theRational)
        => new(theName,
               s =>
               {
                   using var aParameters = new N.ShapeCustom_RestrictionParameters();
                   return N.ShapeCustom.BSplineRestriction(s, theTol3d, theTol2d, theMaxDegree, theMaxNbSegment, NC(theCont3d),
                                                           NC(theCont2d), theDegree, theRational, aParameters);
               },
               s => Customize.BSplineRestriction(s, theTol3d, theTol2d, theMaxDegree, theMaxNbSegment, theCont3d, theCont2d,
                                                   theDegree, theRational, new RestrictionParameters()));

    // Draw's bsplres defaults (SWDRAW_ShapeCustom): the modification's own defaults
    private static readonly Op s_bsplres = BSplineRestriction("bsplres", 0.01, 1e-6, 9, 10000, Continuity.C1,
                                                              Continuity.C2, true, false);

    internal static readonly Op[] s_modifications =
    [
        new("DirectFaces", N.ShapeCustom.DirectFaces, s => Customize.DirectFaces(s)),
        new("ScaleShape(2.5)", s => N.ShapeCustom.ScaleShape(s, 2.5), s => Customize.ScaleShape(s, 2.5)),
        new("ScaleShape(0.001)", s => N.ShapeCustom.ScaleShape(s, 0.001), s => Customize.ScaleShape(s, 0.001)),
        new("ConvertToRevolution", N.ShapeCustom.ConvertToRevolution, s => Customize.ConvertToRevolution(s)),
        new("SweptToElementary", N.ShapeCustom.SweptToElementary, s => Customize.SweptToElementary(s)),
        new("ConvertToBSpline", s => N.ShapeCustom.ConvertToBSpline(s, true, true, true, false),
            s => Customize.ConvertToBSpline(s, true, true, true, false)),
        new("ConvertToBSpline(planes, no offsets)", s => N.ShapeCustom.ConvertToBSpline(s, true, true, false, true),
            s => Customize.ConvertToBSpline(s, true, true, false, true)),
    ];

    private static (Shape?, string?) RunPort(Op theOp, Shape theShape)
    {
        try
        {
            return (theOp.Port(theShape), null);
        }
        catch (Exception e) when (ShapeFixOracleRun.ErrorOf(e) is not null)
        {
            return (null, ShapeFixOracleRun.ErrorOf(e));
        }
        catch (NullReferenceException)
        {
            // where native dereferences null (SweptToElementary's NewCurve2d on the modifier's null face,
            // occt-issues.md): an access violation natively, which build123d.NET's signal handler reports (decision 917)
            return (null, "OSD_Exception_ACCESS_VIOLATION");
        }
    }

    private static (N.TopoDS_Shape?, string?) RunNative(Op theOp, N.TopoDS_Shape theShape)
    {
        try
        {
            return (theOp.Native(theShape), null);
        }
        catch (Exception e) when (ShapeFixOracleRun.ErrorOf(e) is not null)
        {
            return (null, ShapeFixOracleRun.ErrorOf(e));
        }
    }

    internal static void Compare(ShapeFixOracleRun theRun, string theName, N.TopoDS_Shape theShape, Op theOp)
    {
        if (theRun.Read(theShape) is not (N.TopoDS_Shape aNIn, Shape aPIn))
        {
            return;
        }
        string aPInText = theRun.PortText(aPIn);
        (N.TopoDS_Shape? aNRes, string? aNError) = RunNative(theOp, aNIn);
        (Shape? aPRes, string? aPError) = RunPort(theOp, aPIn);
        // The Free and Checked columns are masked where native clears the Checked bit of its own input's sub-shapes that
        // the modification leaves alone (BRepTools_Modifier's SetShapeFlags(S, S): Modified(true) clears Checked), which
        // the port's frozen input keeps (decision 347)
        theRun.Check($"{theName} [{theOp.Name}]", aNRes, aNError, "", aPRes, aPError, "", aNIn, aPIn, aPInText);
    }

    [Fact]
    public void BSplineRestriction_as_ToSplines_on_primitives_and_Boolean_results()
    {
        var aWatch = Stopwatch.StartNew();
        var anOracle = new Oracle(output, 20261101);
        using var aRun = new ShapeFixOracleRun(output, "shcustom");
        int[] aDegrees = [1, 2, 3, 3, 5, 8];
        double[] aTolerances = [1e-3, 1e-3, 1e-2, 1e-4];
        foreach ((string aName, N.TopoDS_Shape aShape) in Tape.Budget(Primitives(anOracle).Concat(ShapeUpgradeUnifySameDomainOracleTests.BooleanResults(anOracle, 120))))
        {
            Compare(aRun, aName, aShape, ToSplines(3, 1e-3, false)); // build123d.NET's defaults
            Compare(aRun, aName, aShape, ToSplines(aDegrees[anOracle.Int(0, aDegrees.Length - 1)],
                                                   aTolerances[anOracle.Int(0, aTolerances.Length - 1)], anOracle.Int(0, 1) == 0));
        }
        aRun.Report("BSplineRestriction as ToSplines on primitives and Boolean results", aWatch.Elapsed);
        KnownDifferences.Check(output, aRun.Differences.Select(d => "primitives: " + d), Known, k => k.Contains(": primitives: ", StringComparison.Ordinal));
    }

    [Fact]
    public void All_functions_on_generated_swept_mirrored_and_conical_shapes()
    {
        var aWatch = Stopwatch.StartNew();
        var anOracle = new Oracle(output, 20261102);
        using var aRun = new ShapeFixOracleRun(output, "shcustom");
        foreach ((string aName, N.TopoDS_Shape aShape) in Tape.Budget(Primitives(anOracle).Concat(Swept(anOracle))))
        {
            foreach (Op anOp in s_modifications)
            {
                Compare(aRun, aName, aShape, anOp);
            }
            Compare(aRun, aName, aShape, s_bsplres);
            Compare(aRun, aName, aShape, ToSplines(3, 1e-3, false));
        }
        aRun.Report("ShapeCustom on generated shapes", aWatch.Elapsed);
        KnownDifferences.Check(output, aRun.Differences.Select(d => "generated: " + d), Known, k => k.Contains(": generated: ", StringComparison.Ordinal));
    }

    /// <summary>The six functions on the heal group's public inputs and data/occ's shapes (up to 300 kB).</summary>
    [Fact]
    public void All_functions_on_the_heal_groups_and_data_occs_shapes()
    {
        var aWatch = Stopwatch.StartNew();
        using var aRun = new ShapeFixOracleRun(output, "shcustom");
        foreach ((string aFile, string _) in Tape.Budget(aRun.Inputs(300_000), isSpread: true))
        {
            if (ShapeFixOracleRun.NativeRead(aFile) is not N.TopoDS_Shape aShape)
            {
                continue;
            }
            string aName = Path.GetFileName(aFile);
            foreach (Op anOp in s_modifications)
            {
                Compare(aRun, aName, aShape, anOp);
            }
        }
        aRun.Report("ShapeCustom's modifications on the heal group's and data/occ's shapes", aWatch.Elapsed);
        KnownDifferences.Check(output, aRun.Differences.Select(d => "heal groups, all: " + d), Known, k => k.Contains(": heal groups, all: ", StringComparison.Ordinal));
    }

    /// <summary>BSplineRestriction on the heal group's public inputs and data/occ's shapes (up to 100 kB).</summary>
    [Fact]
    public void BSplineRestriction_on_the_heal_groups_and_data_occs_shapes()
    {
        var aWatch = Stopwatch.StartNew();
        using var aRun = new ShapeFixOracleRun(output, "shcustom");
        foreach ((string aFile, string _) in Tape.Budget(aRun.Inputs(100_000), isSpread: true))
        {
            if (ShapeFixOracleRun.NativeRead(aFile) is not N.TopoDS_Shape aShape)
            {
                continue;
            }
            string aName = Path.GetFileName(aFile);
            Compare(aRun, aName, aShape, ToSplines(3, 1e-3, false));
            Compare(aRun, aName, aShape, s_bsplres);
        }
        aRun.Report("BSplineRestriction on the heal group's and data/occ's shapes", aWatch.Elapsed);
        KnownDifferences.Check(output, aRun.Differences.Select(d => "heal groups, restriction: " + d), Known, k => k.Contains(": heal groups, restriction: ", StringComparison.Ordinal));
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Generated inputs

    private static N.TopoDS_Shape Shape(N.BRepBuilderAPI_MakeShape theMaker)
    {
        using (theMaker)
        {
            return theMaker.Shape();
        }
    }

    private static Frame3D Frame(Oracle theO)
    {
        Direction3D aZ = theO.Dir();
        Direction3D aRef = theO.Dir();
        Direction3D aX = aZ.Crossed(aRef.IsParallel(aZ, 0.1) ? (aZ.IsParallel(new Direction3D(1, 0, 0), 0.1) ? new Direction3D(0, 1, 0) : new Direction3D(1, 0, 0)) : aRef);
        return new Frame3D(new Point3D(theO.Real(-20, 20), theO.Real(-20, 20), theO.Real(-20, 20)), aZ, aX);
    }

    private static N.TopoDS_Shape Mirrored(N.TopoDS_Shape theShape, in Frame3D thePlane)
    {
        using var aT = new N.gp_Trsf();
        using N.gp_Ax2 aA = Oracle.ToNative(thePlane);
        aT.SetMirror(aA);
        return Shape(new N.BRepBuilderAPI_Transform(theShape, aT, true));
    }

    /// <summary>Primitives at random placements, a cone of negative semi-angle, and some mirrored (indirect surfaces).</summary>
    internal static IEnumerable<(string Name, N.TopoDS_Shape Shape)> Primitives(Oracle theO)
    {
        for (int i = 0; i < 24; i++)
        {
            Frame3D aF = Frame(theO);
            using N.gp_Ax2 aA = Oracle.ToNative(aF);
            double a = theO.Real(1, 10), b = theO.Real(1, 10), c = theO.Real(1, 10);
            (string aName, N.TopoDS_Shape aShape) = (i % 6) switch
            {
                0 => ("box", Shape(new N.BRepPrimAPI_MakeBox(aA, a, b, c))),
                1 => ("cylinder", Shape(new N.BRepPrimAPI_MakeCylinder(aA, a, c))),
                2 => ("cone", Shape(new N.BRepPrimAPI_MakeCone(aA, a, a * theO.Real(0, 0.8), c))),
                3 => ("cone of negative semi-angle", Shape(new N.BRepPrimAPI_MakeCone(aA, a * theO.Real(0, 0.8), a, c))),
                4 => ("sphere", Shape(new N.BRepPrimAPI_MakeSphere(aA, a))),
                _ => ("torus", Shape(new N.BRepPrimAPI_MakeTorus(aA, a + b, Math.Min(a, b) * 0.5))),
            };
            yield return ($"{aName} {i}", aShape);
            if (i % 2 == 0)
            {
                yield return ($"mirrored {aName} {i}", Mirrored(aShape, Frame(theO)));
            }
        }
    }

    /// <summary>
    /// Prisms and revolutions of lines, circles and B-spline curves (surfaces of extrusion and revolution, some of them
    /// elementary in disguise), some placed at a location.
    /// </summary>
    internal static IEnumerable<(string Name, N.TopoDS_Shape Shape)> Swept(Oracle theO)
    {
        for (int i = 0; i < 24; i++)
        {
            Frame3D aF = Frame(theO);
            using N.gp_Ax2 aA = Oracle.ToNative(aF);
            double r = theO.Real(1, 10);
            N.TopoDS_Shape anEdge;
            string aCurve;
            switch (i % 3)
            {
                case 0:
                {
                    using var aCirc = new N.gp_Circ(aA, r);
                    anEdge = Shape(new N.BRepBuilderAPI_MakeEdge(aCirc, 0, theO.Real(1, 2 * Math.PI)));
                    aCurve = "arc";
                    break;
                }
                case 1:
                {
                    using N.gp_Pnt aP1 = Oracle.ToNative(aF.Location);
                    using N.gp_Pnt aP2 = Oracle.ToNative(aF.Location.Translated(new Vector3D(aF.XDirection) * r));
                    anEdge = Shape(new N.BRepBuilderAPI_MakeEdge(aP1, aP2));
                    aCurve = "segment";
                    break;
                }
                default:
                {
                    // a cubic B-spline in the frame's XZ plane
                    var aPoles = new N.TColgp_Array1OfPnt(1, 5);
                    for (int k = 1; k <= 5; k++)
                    {
                        Point3D aP = aF.Location.Translated(new Vector3D(aF.XDirection) * (r + theO.Real(0, 3))
                                                             + new Vector3D(aF.Direction) * (k * 2.0));
                        using N.gp_Pnt aNP = Oracle.ToNative(aP);
                        aPoles.SetValue(k, aNP);
                    }
                    using var aBuilder = new N.GeomAPI_PointsToBSpline(aPoles);
                    anEdge = Shape(new N.BRepBuilderAPI_MakeEdge(aBuilder.Curve()));
                    aCurve = "B-spline";
                    break;
                }
            }
            if (i % 2 == 0)
            {
                using N.gp_Vec aV = Oracle.ToNative(new Vector3D(aF.YDirection) * theO.Real(1, 10));
                yield return ($"prism of {aCurve} {i}", Shape(new N.BRepPrimAPI_MakePrism(anEdge, aV)));
            }
            else
            {
                // about the frame's Z axis, or the axis through the frame's origin along X for a segment (a cone or plane)
                Axis3D anAxis = new Axis3D(aF.Location, i % 3 == 1 ? aF.YDirection : aF.Direction);
                using N.gp_Ax1 aNAxis = Oracle.ToNative(anAxis);
                double anAngle = theO.Int(0, 1) == 0 ? 2 * Math.PI : theO.Real(0.5, 6);
                yield return ($"revolution of {aCurve} {i}", Shape(new N.BRepPrimAPI_MakeRevol(anEdge, aNAxis, anAngle)));
            }
        }
    }
}
