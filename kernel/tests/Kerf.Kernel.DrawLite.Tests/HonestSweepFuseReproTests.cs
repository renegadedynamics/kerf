// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text.RegularExpressions;
using Kerf.Kernel.DrawLite;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// Lane ACT (0.13.0), for the follow-up lane: OCCT's bug25983_1 (a knurl swept along a B-spline, fused with its mirror)
/// with the sweep stating its fit's error, Kerf's default (decision 93202), where Draw-lite's sweeps state OCCT's
/// tolerances for native parity. Each knurl's volume is 27.6693. With OCCT's tolerances the fuse is a solid of 32.8359
/// (20 vertices, 14 faces; native's own result is under an OCCT TODO, its script expecting 24 faces and 54.0383); with
/// the sweep stating its fit's error the fuse is empty (no vertices, volume 0), and the kernel's Boolean doesn't refuse
/// it: a silent wrong, for the follow-up lane.
/// </summary>
public class HonestSweepFuseReproTests
{
    [Fact(Skip = "ACT follow-up: the fuse of honestly toleranced sweeps gives no faces (a silent wrong in the Boolean); unskip in the lane that fixes it")]
    public void A_knurl_swept_with_honest_tolerances_fuses_with_its_mirror() => FusesWithItsMirror(honest: true);

    // The control: the same with OCCT's stated tolerances, as the corpus case runs it
    [Fact]
    public void A_knurl_swept_with_OCCT_tolerances_fuses_with_its_mirror() => FusesWithItsMirror(honest: false);

    private static void FusesWithItsMirror(bool honest)
    {
        string aBrep = Directory.EnumerateFiles(DrawResourcesTests.OcctTestDataDirectory, "bug25983_deform-fusion1-tcl-BSpline.brep",
                                                SearchOption.AllDirectories).First().Replace('\\', '/');
        var aDI = new DrawInterpreter();
        aDI.LoadDrawResources(DrawResourcesTests.ResourcesDirectory);
        aDI.Eval($"restore {aBrep} BSpline");
        aDI.Eval("wire Knurling-0-spine BSpline");
        aDI.Eval("mksweep Knurling-0-spine");
        aDI.Eval("setsweep -FR");
        aDI.Eval("polyline DWire 0 0 0 1 -0.9999999999999998 0 1.0000000000000002 0.9999999999999998 0 0 0 0");
        aDI.Eval("trotate DWire 0 0 0 1 0 0 134.99999999999693");
        aDI.Eval("ttranslate DWire 9 0 0");
        aDI.Eval("addsweep DWire");
        if (honest)
        {
            BRepTestPipeShellCommands.StateHonestly(aDI);
        }
        aDI.Eval("buildsweep Knurling -C -S");
        aDI.Eval("copy Knurling Clone");
        aDI.Eval("tmirror Clone 0 0 0 1 0 0");
        aDI.Eval("bfuse result Knurling Clone");
        // A union holds at least the larger of its operands and at most both: each knurl is 27.6693
        double aKnurl = Volume(aDI, "Knurling"), aClone = Volume(aDI, "Clone"), aFused = Volume(aDI, "result");
        Assert.InRange(aFused, Math.Max(aKnurl, aClone) * (1 - 1e-6), (aKnurl + aClone) * (1 + 1e-6));
    }

    private static double Volume(DrawInterpreter theDI, string theName)
        => double.Parse(Regex.Match(theDI.Eval($"vprops {theName}"), @"Mass :\s+(\S+)").Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
}
