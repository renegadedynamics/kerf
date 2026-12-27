// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: numbers mixed so that a set's exclusive sum is zero only where each is there an even number of times, but for one
/// chance in 2 to the 64th: whether every side of a mesh is two triangles', without a table of them (decision 84406).
/// </summary>
internal static class Mixed
{
    /// <summary>The bits of <paramref name="x"/> mixed (the finisher of SplitMix64).</summary>
    public static ulong Of(ulong x)
    {
        x += 0x9E3779B97F4A7C15;
        x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9;
        x = (x ^ (x >> 27)) * 0x94D049BB133111EB;
        return x ^ (x >> 31);
    }

    /// <summary>A point's numbers mixed, the same for 0 and -0.</summary>
    public static ulong Of(in Vector3D p) =>
        Of(Of(Of(BitConverter.DoubleToUInt64Bits(p.X + 0.0)) + BitConverter.DoubleToUInt64Bits(p.Y + 0.0)) + BitConverter.DoubleToUInt64Bits(p.Z + 0.0));
}
