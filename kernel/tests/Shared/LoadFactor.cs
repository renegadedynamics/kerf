// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;

namespace Kerf.Tests.Shared;

/// <summary>
/// How much slower this machine runs now than a quiet one, for the tests that guard a cost in wall-clock time (lane TIM,
/// decision 97502: Kerf's own limits are counted work; a test's bound on how long something takes is the one place time
/// stays): a fixed piece of arithmetic timed now, against what it takes on a quiet machine, at least 1. A bound times it
/// stretches with the machine's load (the suites side by side) and stays as tight as it was on a quiet machine.
/// </summary>
internal static class LoadFactor
{
    // What the work takes on a quiet machine (the owner's, Release: 4.7 to 5.3 ms measured, lane TIM), in milliseconds
    private const double QuietMs = 5;

    /// <summary>The factor now: the work's median of three timings against the quiet machine's, at least 1.</summary>
    public static double Now() => Math.Max(1, MedianMs() / QuietMs);

    /// <summary>The work's median of three timings now, in milliseconds.</summary>
    public static double MedianMs()
    {
        var took = new double[3];
        for (int i = 0; i < took.Length; i++)
        {
            var clock = Stopwatch.StartNew();
            Work();
            took[i] = clock.Elapsed.TotalMilliseconds;
        }
        Array.Sort(took);
        return took[1];
    }

    /// <summary>A bound of <paramref name="quiet"/> on a quiet machine, stretched by the load now.</summary>
    public static TimeSpan Stretched(TimeSpan quiet) => quiet * Now();

    // Arithmetic the JIT can't drop: a recurrence whose result is checked
    private static void Work()
    {
        double x = 0.5;
        for (int i = 0; i < 4_000_000; i++)
        {
            x = 3.9 * x * (1 - x);
        }
        if (!double.IsFinite(x))
        {
            throw new InvalidOperationException("unreachable");
        }
    }
}
