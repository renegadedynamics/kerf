// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Topology.Adaptors;

/// <summary>
/// Whether an attempt at the Boolean being made was refused because a curve ran away round a surface: a section's end moved
/// more than four turns round it, or a face over more than a million of its periods (decisions 86701 and 86702). Such an
/// attempt used to run for minutes or days, so what the ways of making the Boolean again gave after it was never seen, and
/// some were valid and wrong: a cut that removed nothing. From then on a way is kept only if <see cref="Kerf.Booleans.PointProof"/> proves
/// it (decision 86705).
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="Kerf.Booleans.BooleanChecks"/> is, round one Boolean and the ways it is made again; one opened
/// inside another is part of it. Not kept by <see cref="Kerf.Booleans.BooleanChecks"/>, whose scope may hold a whole rebuild's Booleans.
/// </remarks>
internal static class RunawayCurves
{
    private static readonly AsyncLocal<AmbientScope<Seen>?> Innermost = new();

    // Set from any of a Boolean's parallel jobs, and never cleared
    internal sealed class Seen
    {
        public volatile bool Refused, Endless;
    }

    /// <summary>Opens the scope of one Boolean, or joins the one open here.</summary>
    internal static Scope Use() =>
        AmbientScope<Seen>.Live(Innermost.Value) is null ? new Scope(AmbientScope<Seen>.Open(Innermost, new Seen())) : default;

    /// <summary>
    /// Says that an attempt is refused for a curve that ran away; <paramref name="endless"/> for one over so many periods that the
    /// attempt never ended in practice, so that no Boolean that met it gave a result at all.
    /// </summary>
    internal static void Report(bool endless = false)
    {
        if (AmbientScope<Seen>.Live(Innermost.Value) is { } scope)
        {
            scope.Value.Refused = true;
            if (endless)
            {
                scope.Value.Endless = true;
            }
        }
    }

    /// <summary>Whether an attempt at the Boolean being made here was refused so.</summary>
    internal static bool Refused => AmbientScope<Seen>.Live(Innermost.Value)?.Value.Refused == true;

    /// <summary>Whether one was refused for a curve over more than a million periods (decision 86702).</summary>
    internal static bool Endless => AmbientScope<Seen>.Live(Innermost.Value)?.Value.Endless == true;

    /// <summary>What <see cref="Use"/> returns: disposing it ends the scope it opened, and does nothing for one it joined.</summary>
    internal readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Seen>? _scope;

        internal Scope(AmbientScope<Seen> scope) => _scope = scope;

        public void Dispose() => _scope?.End(Innermost);
    }
}
