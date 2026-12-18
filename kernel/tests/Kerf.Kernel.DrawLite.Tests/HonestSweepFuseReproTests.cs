// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text.RegularExpressions;
using Kerf.Booleans;
using Kerf.Kernel.DrawLite;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DrawLite.Tests;

/// <summary>
/// OCCT's bug25983_1: a knurl swept along a B-spline, fused with its mirror (lanes ACT and EFU of 0.13.0, decisions 94001 to
/// 94003). Each knurl is 27.6693. The union, measured independently along lines through both (decision 94003), is 54.039
/// within 0.003 (their common 1.297 to 1.302, along x and along z); native's own script expects 54.0383 under an OCCT TODO.
/// <list type="bullet">
/// <item>With the sweep stating its fit's error (decision 93202) the engine's fuse built no solid and said nothing: it now
/// fails, <c>BOPAlgo_AlertSolidBuilderFailed</c> (decision 94001).</item>
/// <item>With OCCT's stated tolerances it gave native's own wrong 32.8359 (a whole knurl and one piece of the other), its
/// solid builder dropping the faces of a shell that didn't close: that fails the same way now.</item>
/// <item>The public Boolean, at either tolerance, gives the union or fails: made the other way round it gave 54.0208 at the
/// honest tolerances, 0.02 short, which the check of volumes passed; a result made again is now kept only where the common
/// made the same way agrees with it (decision 94002).</item>
/// </list>
/// </summary>
public class HonestSweepFuseReproTests(ITestOutputHelper output)
{
    // The union, from the knurl's own volume and the common measured along lines (decision 94003), along x and along z: 54.039 ± 0.003; the window holds every estimate
    // and native's 54.0383, and none of the wrong results (54.0294, 54.0208, 32.84, 0)
    private const double Union = 54.039;
    private const double UnionWithin = 0.006;

    // Draw-lite runs the engine as native does, unchecked: OCCT's tolerances gave native's own wrong 32.8359 (a whole knurl
    // and one piece of the other; OCCT's script has it under a TODO), the honest ones nothing
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_knurl_swept_fuses_with_its_mirror_or_fails_loudly(bool honest)
    {
        DrawInterpreter aDI = Knurls(honest);
        string aSaid = aDI.Eval("bfuse result Knurling Clone");
        if (aDI.GetShape("result").IsDefault)
        {
            Assert.Contains("Error: Building Fused solid has failed", aSaid, StringComparison.Ordinal);
            output.WriteLine("refused");
            return;
        }
        Assert.InRange(Volume(aDI, "result"), Union - UnionWithin, Union + UnionWithin);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void The_public_fuse_of_a_knurl_and_its_mirror_is_their_union_or_fails(bool honest)
    {
        DrawInterpreter aDI = Knurls(honest);
        Result<ShapeWithHistory<Shape>> aFused = BooleanOperations.Fuse([aDI.GetShape("Knurling")], [aDI.GetShape("Clone")]);
        if (!aFused.IsSuccess)
        {
            Assert.NotNull(aFused.Error);
            output.WriteLine($"refused: {aFused.Error.Code.Value}");
            return;
        }
        aDI.SetShape("result", aFused.Value.Shape);
        output.WriteLine($"fused: {Volume(aDI, "result")}");
        Assert.InRange(Volume(aDI, "result"), Union - UnionWithin, Union + UnionWithin);
    }

    // ACT review 3: the knurl swept by the public sweep, fitted to OCCT's 1e-4 and to Kerf's default 1e-5, its faces stating
    // their fit's error, fused with its mirror by the public Boolean: the union or a failure, never a wrong solid
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void The_public_sweep_of_a_knurl_fuses_with_its_mirror_or_fails(double tolerance)
    {
        DrawInterpreter aDI = Knurls(honest: true);
        var aSwept = global::Kerf.Construction.Sweeps.Sweep(aDI.GetShape("DWire"), (Wire)aDI.GetShape("Knurling-0-spine"),
            new global::Kerf.Construction.SweepOptions
            {
                Frame = global::Kerf.Construction.SweepFrame.Frenet, Transition = global::Kerf.Construction.TransitionMode.RightCorner,
                MakeSolid = true, Tolerance = tolerance,
            });
        Assert.True(aSwept.IsSuccess, aSwept.Error?.Message);
        aDI.SetShape("knurl", aSwept.Value.Shape);
        aDI.Eval("copy knurl mirror");
        aDI.Eval("tmirror mirror 0 0 0 1 0 0");
        Assert.Equal(27.6693, Volume(aDI, "knurl"), 3);
        Result<ShapeWithHistory<Shape>> aFused = BooleanOperations.Fuse([aDI.GetShape("knurl")], [aDI.GetShape("mirror")]);
        if (!aFused.IsSuccess)
        {
            Assert.NotNull(aFused.Error);
            output.WriteLine($"refused: {aFused.Error.Code.Value}");
            return;
        }
        aDI.SetShape("result", aFused.Value.Shape);
        output.WriteLine($"fused: {Volume(aDI, "result")}");
        Assert.InRange(Volume(aDI, "result"), Union - UnionWithin, Union + UnionWithin);
    }

    private static DrawInterpreter Knurls(bool honest)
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
        Assert.Equal(27.6693, Volume(aDI, "Knurling"), 4);
        return aDI;
    }

    private static double Volume(DrawInterpreter theDI, string theName)
        => double.Parse(Regex.Match(theDI.Eval($"vprops {theName}"), @"Mass :\s+(\S+)").Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
}
