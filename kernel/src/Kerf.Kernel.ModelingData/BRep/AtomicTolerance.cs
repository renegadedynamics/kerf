// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Topology.Brep;

/// <summary>
/// The raise of a stored tolerance to the larger of it and a value, as an atomic maximum (decision 95201): OCCT's
/// read-compare-write (<c>if (t > tol) tol = t</c>) can lose a larger value to a concurrent smaller one when parallel
/// solvers share a vertex or an edge. A compare-and-swap loop needs no lock, and the largest value wins in any order.
/// </summary>
internal static class AtomicTolerance
{
    /// <summary>
    /// Sets <paramref name="tolerance"/> to <paramref name="t"/> if <paramref name="t"/> is larger; a NaN, smaller or equal
    /// value leaves it as it is (as the read-compare-write did).
    /// </summary>
    public static void Raise(ref double tolerance, double t)
    {
        double current = Volatile.Read(ref tolerance);
        while (t > current)
        {
            double seen = Interlocked.CompareExchange(ref tolerance, t, current);
            // the exchange compares bits (0.0 and -0.0 differ), so the test does too
            if (BitConverter.DoubleToInt64Bits(seen) == BitConverter.DoubleToInt64Bits(current))
            {
                break;
            }
            current = seen;
        }
    }
}
