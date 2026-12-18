// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Geometry;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// The point/surface extrema add the surface's nearest point after OCCT's where every extremum OCCT found is further than
/// a point of the surface in hand (lane EXT's far feet, branch fix/extps-far-feet): the port's extrema are then native's,
/// in order, and one more. Each such projection is checked here apart from native: the added extremum is a point of the
/// surface at its parameters, inside the range asked, at the distance given, and nearer than every extremum native found,
/// by more than Precision.Confusion; so native's nearest wasn't the nearest. Where none is added, native's are compared
/// as before.
/// </summary>
internal static class NearerFoot
{
    /// <summary>Whether the port's projection has native's extrema and one more, added.</summary>
    public static bool Added(int theNativeNb, ProjectPointOnSurface thePort) =>
        theNativeNb > 0 && thePort.IsDone && thePort.NbPoints() == theNativeNb + 1;

    /// <summary>
    /// Checks the added extremum against <paramref name="theNativeLower"/>, native's least distance, and that the port's
    /// nearest is it.
    /// </summary>
    public static void Check(ProjectPointOnSurface thePort, Surface theSurface, Point3D theP, double theNativeLower,
        double theU1, double theU2, double theV1, double theV2, string theWhat)
    {
        int anAdded = thePort.NbPoints();
        thePort.Parameters(anAdded, out double aU, out double aV);
        Point3D aPoint = thePort.Point(anAdded);
        double aScale = Math.Max(1.0, aPoint.XYZ().Modulus());
        // the surface's own evaluation; an offset surface's adaptor (the extrema's) and its own may part in the last digits
        double aGap = theSurface.Value(aU, aV).DistanceTo(aPoint);
        Assert.True(aGap <= 1e-9 * aScale, $"{theWhat}: the added foot is the surface's point at ({aU:R}, {aV:R}), {aGap:R} apart");
        double aPU = Precision.PConfusion();
        Assert.True(aU >= theU1 - aPU && aU <= theU2 + aPU && aV >= theV1 - aPU && aV <= theV2 + aPU,
                    $"{theWhat}: the added foot ({aU:R}, {aV:R}) is in [{theU1:R}, {theU2:R}] x [{theV1:R}, {theV2:R}]");
        Assert.True(Math.Abs(thePort.Distance(anAdded) - theP.DistanceTo(aPoint)) <= 1e-12 * aScale, $"{theWhat}: the added foot's distance");
        Assert.True(thePort.Distance(anAdded) + Precision.Confusion() < theNativeLower,
                    $"{theWhat}: the added foot, {thePort.Distance(anAdded):R}, nearer than native's nearest, {theNativeLower:R}");
        Assert.Equal(thePort.Distance(anAdded), thePort.LowerDistance());
        thePort.LowerDistanceParameters(out double aLU, out double aLV);
        Assert.Equal((aU, aV), (aLU, aLV));
    }
}
