// Port of: src/ModelingAlgorithms/TKHLR/GTests/HLRBRep_Surface_Test.cxx (upstream ec0167b409 and 8f817f5da5, after V8_0_1)
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.HiddenLines;
using Kerf.Engine.HiddenLines.Algorithm;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Upstream's GTest of HLRBRep_Surface, from the two commits grafted after 8.0.1 (decisions 59001, 59002): a B-spline face
/// keeps its type, so it is sampled by its knots and degree and seen edge-on, and the sample counts over a part of the
/// range are that part's share of the counts, between 5 and all of them.
/// </summary>
public class HLRBRep_SurfaceTests
{
    // A cubic in U, linear in V: its poles in the plane z = v, so seen along z it is edge-on
    private static BSplineSurface Spline()
    {
        var aPoles = new NCollection_Array2<Point3D>(1, 4, 1, 2);
        double[] aY = [0.0, 0.25, -0.25, 0.0];
        for (int i = 1; i <= 4; ++i)
        {
            for (int j = 1; j <= 2; ++j)
            {
                aPoles[i, j] = new Point3D((i - 1) / 3.0, aY[i - 1], j - 1.0);
            }
        }
        var aKnots = new NCollection_Array1<double>(1, 2);
        aKnots[1] = 0.0;
        aKnots[2] = 1.0;
        var aUMultiplicities = new NCollection_Array1<int>(1, 2);
        var aVMultiplicities = new NCollection_Array1<int>(1, 2);
        aUMultiplicities.Init(4);
        aVMultiplicities.Init(2);
        return new BSplineSurface(aPoles, aKnots, aKnots, aUMultiplicities, aVMultiplicities, 3, 1);
    }

    private static HlrSurface Surface(BSplineSurface theSpline)
    {
        var aBuilder = new MakeFace(theSpline, Precision.Confusion());
        Assert.True(aBuilder.IsDone);
        var aSurface = new HlrSurface();
        aSurface.Surface(aBuilder.Face());
        aSurface.Projector(new StrongBox<AlgorithmProjector>(new AlgorithmProjector(new Transform3D(), false, 1.0)));
        return aSurface;
    }

    [Fact]
    public void SplineSamplingAndEdgeOnProjection()
    {
        BSplineSurface aSpline = Spline();
        HlrSurface aSurface = Surface(aSpline);

        Assert.Equal(SurfaceKind.BSplineSurface, aSurface.GetType());
        Assert.Equal(aSpline.UKnotCount * aSpline.UDegree, HiddenLineSurfaceTool.NbSamplesU(aSurface));
        Assert.Equal(aSpline.VKnotCount * aSpline.VDegree, HiddenLineSurfaceTool.NbSamplesV(aSurface));
        Assert.True(aSurface.IsSide(Precision.Confusion(), Precision.Angular()));

        // Upstream raises the degrees and moves the knots of the same spline; a face's surface isn't changed in Kerf, so
        // a new one is made and changed before its face
        BSplineSurface aHigh = Spline();
        aHigh.IncreaseDegree(6, 11);
        var aKnots = new NCollection_Array1<double>(1, 2);
        aKnots[1] = -2.0;
        aKnots[2] = 6.0;
        aHigh.SetUKnots(aKnots);
        aKnots[1] = 100.0;
        aKnots[2] = 104.0;
        aHigh.SetVKnots(aKnots);
        HlrSurface aHighSurface = Surface(aHigh);
        var anAdaptor = aHighSurface.Surface();
        int aUSamples = aHigh.UKnotCount * aHigh.UDegree;
        int aVSamples = aHigh.VKnotCount * aHigh.VDegree;
        Assert.Equal(aUSamples, HiddenLineSurfaceTool.NbSamplesU(aHighSurface, -2.0, 6.0));
        Assert.Equal(aVSamples, HiddenLineSurfaceTool.NbSamplesV(aHighSurface, 100.0, 104.0));
        Assert.Equal(aUSamples / 2, HiddenLineSurfaceTool.NbSamplesU(aHighSurface, -2.0, 2.0));
        Assert.Equal(aVSamples / 2, HiddenLineSurfaceTool.NbSamplesV(aHighSurface, 102.0, 104.0));
        Assert.Equal(5, HiddenLineSurfaceTool.NbSamplesU(aHighSurface, -2.0, -1.5));
        Assert.Equal(5, HiddenLineSurfaceTool.NbSamplesV(aHighSurface, 100.0, 100.25));
        Assert.Equal(aUSamples, HiddenLineSurfaceTool.NbSamplesU(aHighSurface, -4.0, 8.0));
        Assert.Equal(aVSamples, HiddenLineSurfaceTool.NbSamplesV(aHighSurface, 98.0, 106.0));
        Assert.Equal(aUSamples, BSurfaceTool.NbSamplesU(anAdaptor, -2.0, 6.0));
        Assert.Equal(aVSamples, BSurfaceTool.NbSamplesV(anAdaptor, 100.0, 104.0));
        Assert.Equal(aUSamples / 2, BSurfaceTool.NbSamplesU(anAdaptor, -2.0, 2.0));
        Assert.Equal(aVSamples / 2, BSurfaceTool.NbSamplesV(anAdaptor, 102.0, 104.0));
        Assert.Equal(5, BSurfaceTool.NbSamplesU(anAdaptor, -2.0, -1.5));
        Assert.Equal(5, BSurfaceTool.NbSamplesV(anAdaptor, 100.0, 100.25));
        Assert.Equal(aUSamples, BSurfaceTool.NbSamplesU(anAdaptor, -4.0, 8.0));
        Assert.Equal(aVSamples, BSurfaceTool.NbSamplesV(anAdaptor, 98.0, 106.0));
    }
}
