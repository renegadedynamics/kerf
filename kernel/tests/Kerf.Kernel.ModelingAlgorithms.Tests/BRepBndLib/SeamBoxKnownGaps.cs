// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The known gaps of the optimal boxes in <see cref="SeamBoxTests"/>'s sweep, case by case with a bound on each one's
/// shortfall (a quarter more than its own, plus 1e-6), both left to K-40b.
/// </summary>
internal static class SeamBoxKnownGaps
{
    // Faces' optimal boxes that AdjustFaceBox cuts back to their edges' box though the face reaches past them (decision 12403)
    public static readonly Dictionary<string, double> AdjustFaceBoxCuts = new()
    {
        ["spline U d2 m1 inside: face optimal box"] = 0.0174,
        ["offset spline U d2 m1 inside: face optimal box"] = 0.02118,
        ["spline U d2 m1 rational uneven inside: face optimal box"] = 1.014,
        ["offset spline U d2 m1 rational uneven inside: face optimal box"] = 1.2,
        ["offset spline U d2 m1 rational uneven whole: face optimal box"] = 0.5374,
        ["offset spline U d2 m1 rational uneven whole across: face optimal box"] = 0.05262,
        ["spline U d2 m2 whole: face optimal box"] = 0.4076,
        ["spline U d2 m2 whole across: face optimal box"] = 0.3325,
        ["spline U d2 m2 uneven across: face optimal box"] = 0.09344,
        ["spline U d2 m2 rational inside: face optimal box"] = 0.525,
        ["spline U d2 m2 rational whole: face optimal box"] = 0.1745,
        ["spline U d2 m2 rational whole across: face optimal box"] = 0.17,
        ["spline V d2 m2 rational whole: face optimal box"] = 2.15,
        ["spline V d2 m2 rational whole across: face optimal box"] = 2.17,
        ["spline U d2 m2 rational uneven inside: face optimal box"] = 4.617,
        ["spline V d2 m2 rational uneven inside: face optimal box"] = 3.102,
        ["spline Both d2 m2 rational uneven across: face optimal box"] = 0.7586,
        ["spline V d3 m1 uneven whole: face optimal box"] = 0.3955,
        ["spline V d3 m1 uneven whole across: face optimal box"] = 0.398,
        ["offset spline U d3 m2 inside: face optimal box"] = 0.09325,
        ["offset spline U d3 m2 whole: face optimal box"] = 1.573,
        ["offset spline U d3 m2 whole across: face optimal box"] = 1.464,
        ["offset spline U d3 m2 uneven inside: face optimal box"] = 0.002057,
        ["offset spline U d3 m2 uneven whole: face optimal box"] = 0.654,
        ["offset spline U d3 m2 uneven whole across: face optimal box"] = 0.4488,
        ["offset spline U d3 m2 rational whole: face optimal box"] = 0.09339,
        ["spline Both d3 m2 rational inside: face optimal box"] = 0.04418,
        ["spline Both d3 m2 rational uneven inside: face optimal box"] = 0.06591,
        ["spline Both d3 m2 rational uneven across: face optimal box"] = 0.06995,
        ["spline U d3 m3 inside: face optimal box"] = 0.1973,
        ["spline V d3 m3 uneven across: face optimal box"] = 0.05899,
        ["spline U d3 m3 rational across: face optimal box"] = 0.5701,
        ["spline U d3 m3 rational whole: face optimal box"] = 0.8247,
        ["spline U d3 m3 rational whole across: face optimal box"] = 1.978,
        ["spline V d3 m3 rational across: face optimal box"] = 0.08946,
        ["spline V d3 m3 rational whole: face optimal box"] = 0.9701,
        ["spline V d3 m3 rational whole across: face optimal box"] = 0.512,
        ["spline Both d3 m3 rational inside: face optimal box"] = 1.074,
        ["offset spline U d5 m1 uneven inside: face optimal box"] = 0.8299,
        ["spline V d5 m1 rational across: face optimal box"] = 0.1301,
        ["spline V d5 m1 rational uneven inside: face optimal box"] = 0.4585,
        ["offset spline U d5 m2 inside: face optimal box"] = 0.01257,
        ["offset spline U d5 m2 whole: face optimal box"] = 0.009042,
        ["offset spline U d5 m2 whole across: face optimal box"] = 8.16,
        ["offset spline U d5 m2 uneven inside: face optimal box"] = 2.727,
        ["offset spline U d5 m2 rational whole: face optimal box"] = 0.5889,
        ["offset spline U d5 m2 rational whole across: face optimal box"] = 6.684,
        ["spline Both d5 m2 rational uneven inside: face optimal box"] = 0.05303,
        ["spline U d5 m3 whole: face optimal box"] = 1.157,
        ["spline U d5 m3 whole across: face optimal box"] = 1.172,
        ["offset spline U d5 m3 uneven across: face optimal box"] = 0.1789,
        ["spline U d5 m3 rational uneven inside: face optimal box"] = 0.385,
        ["offset spline U d5 m3 rational uneven inside: face optimal box"] = 0.4273,
        ["spline U d5 m3 rational uneven across: face optimal box"] = 0.0006845,
        ["offset spline U d5 m3 rational uneven across: face optimal box"] = 0.1472,
        ["spline U d5 m3 rational uneven whole: face optimal box"] = 0.3119,
        ["offset spline U d5 m3 rational uneven whole: face optimal box"] = 0.4273,
        ["spline U d5 m3 rational uneven whole across: face optimal box"] = 0.3695,
        ["offset spline U d5 m3 rational uneven whole across: face optimal box"] = 5.236,
        ["spline V d5 m3 rational uneven inside: face optimal box"] = 0.6286,
        ["spline U d5 m4 uneven inside: face optimal box"] = 0.00914,
        ["offset spline U d5 m4 uneven inside: face optimal box"] = 0.2804,
        ["spline U d5 m4 uneven across: face optimal box"] = 0.8635,
        ["offset spline U d5 m4 uneven across: face optimal box"] = 1.479,
        ["spline U d5 m4 uneven whole: face optimal box"] = 0.4168,
        ["offset spline U d5 m4 uneven whole: face optimal box"] = 0.8895,
        ["spline U d5 m4 uneven whole across: face optimal box"] = 0.8103,
        ["offset spline U d5 m4 uneven whole across: face optimal box"] = 1.277,
        ["spline U d5 m4 rational inside: face optimal box"] = 1.466,
        ["offset spline U d5 m4 rational inside: face optimal box"] = 1.712,
        ["offset spline U d5 m4 rational whole: face optimal box"] = 1.705,
        ["offset spline U d5 m4 rational whole across: face optimal box"] = 11.31,
        ["spline V d5 m4 rational inside: face optimal box"] = 0.01811,
        ["spline U d5 m4 rational uneven inside: face optimal box"] = 0.5339,
        ["offset spline U d5 m4 rational uneven inside: face optimal box"] = 0.1961,
        ["spline U d5 m4 rational uneven whole across: face optimal box"] = 1.033,
        ["spline V d5 m4 rational uneven inside: face optimal box"] = 2.249,
        ["spline V d5 m4 rational uneven whole: face optimal box"] = 2.095,
        ["spline V d5 m4 rational uneven whole across: face optimal box"] = 1.91,
        ["spline Both d5 m4 rational uneven inside: face optimal box"] = 0.004145,
        ["spline Both d5 m5 inside: face optimal box"] = 0.1991,
        ["spline U d5 m5 uneven inside: face optimal box"] = 0.3641,
        ["spline U d5 m5 uneven whole: face optimal box"] = 0.01557,
        ["spline V d5 m5 uneven inside: face optimal box"] = 0.1424,
        ["spline U d5 m5 rational across: face optimal box"] = 0.6961,
        ["spline V d5 m5 rational inside: face optimal box"] = 0.2502,
        ["spline V d5 m5 rational whole: face optimal box"] = 0.3037,
        ["spline V d5 m5 rational whole across: face optimal box"] = 0.3091,
        ["spline Both d5 m5 rational inside: face optimal box"] = 0.06894,
        ["spline U d5 m5 rational uneven inside: face optimal box"] = 1.375,
        ["spline V d5 m5 rational uneven across: face optimal box"] = 1.735,
        ["spline V d5 m5 rational uneven whole: face optimal box"] = 1.793,
        ["spline V d5 m5 rational uneven whole across: face optimal box"] = 1.802,
    };

    // How many of those the default run (every fourth case) takes
    public const int AdjustFaceBoxCutsSampled = 38;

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
