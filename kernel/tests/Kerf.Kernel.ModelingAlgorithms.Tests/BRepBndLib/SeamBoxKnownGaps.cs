// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The known gaps of the optimal boxes in <see cref="SeamBoxTests"/>'s sweep, case by case with a bound on each one's
/// shortfall (a quarter more than its own, plus 1e-6): decision 12403's cuts, closed by decision 12701 but for one, and
/// decision 12406's searches.
/// </summary>
internal static class SeamBoxKnownGaps
{
    // Faces' optimal boxes cut back to their edges' box though the face reaches past them. Decision 12403's 118 are closed:
    // AdjustFaceBox now cuts a side only where no interior critical point or crease lies beyond the boundary (decision 12701).
    // The one left is cut rightly, its extreme on its boundary (at u = 2.6 where a C0 knot line, v = 2, meets it: a peak of
    // y = 9.74402 the boundary's searched reading, 9.54386, misses), so it is decision 12406's gap, the numerical search of a
    // boundary curve's image falling short at extreme weights, reached through the cut; kept under this name as the sweep
    // tells the gaps by the path that made the box
    public static readonly Dictionary<string, double> AdjustFaceBoxCuts = new()
    {
        ["spline V d5 m5 rational inside: face optimal box"] = 0.2502,
    };

    // How many of those the default run (every fourth case) takes
    public const int AdjustFaceBoxCutsSampled = 1;

    // Surfaces', curves', edges' and faces' optimal boxes whose numerical search falls short at extreme weights (decision 12406)
    public static readonly Dictionary<string, double> OptimalSearches = new()
    {
        ["spline Both d3 m3 rational whole: surface optimal box"] = 0.4592,
        ["spline Both d3 m3 rational whole: face optimal box"] = 0.4592,
        ["curve d3 m3 rational inside: curve optimal box"] = 0.6179,
        ["curve d3 m3 rational inside: edge optimal box"] = 0.6179,
        ["spline U d5 m5 rational whole: surface optimal box"] = 0.04561,
        ["spline U d5 m5 rational whole: face optimal box"] = 0.04561,
        ["trimmed spline U d5 m5 rational whole: face optimal box"] = 0.04561,
    };

    // How many of those the default run takes
    public const int OptimalSearchesSampled = 4;
}
