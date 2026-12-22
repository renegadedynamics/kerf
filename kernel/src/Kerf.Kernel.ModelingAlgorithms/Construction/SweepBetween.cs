// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 83202): what a sweep does past its sections,
/// measured on the sweep's own laws before it is built (<see cref="Sweeps.Measure"/>).
/// </summary>
internal static class SweepBetween
{
    /// <summary>What the sweep does past its sections; null for one section, or where its sections' law isn't made.</summary>
    public static SweepThrough? Through(MakePipeShell pipe, LocationLaw location)
    {
        if (pipe.ThroughSections is not var (law, _))
        {
            return null;
        }

        IReadOnlyList<double> places = law.Places;
        location.CurvilinearBounds(location.LawCount, out _, out double length);
        bool closed = location.IsClosed();
        double before = closed ? 0 : Math.Max(0, places[0]), after = closed ? 0 : Math.Max(0, length - places[^1]);
        return new SweepThrough(before, after);
    }
}
