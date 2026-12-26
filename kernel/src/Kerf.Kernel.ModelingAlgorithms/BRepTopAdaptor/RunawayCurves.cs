// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Engine.Topology.Adaptors;

/// <summary>
/// Whether an attempt at the Boolean being made was stopped because a curve ran away round a surface: a section's end moved
/// more than five turns round it, or a face over more than a million of its periods (decisions 86701 and 86702). Such an
/// attempt used to run for minutes or days, so what is given after it was never seen, and some was valid and wrong: a cut that
/// removed nothing. From then on the Boolean's result is given only if <see cref="Kerf.Booleans.PointProof"/> proves it
/// (decision 86705).
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="Kerf.Booleans.BooleanChecks"/> is: one round a Boolean and all the ways it is
/// made again, and one inside it round each attempt. Not kept by <see cref="Kerf.Booleans.BooleanChecks"/>, whose scope may hold
/// a whole rebuild's Booleans.
/// </remarks>
internal static class RunawayCurves
{
    private static readonly AsyncLocal<AmbientScope<Seen>?> Innermost = new();

    // Set from any of a Boolean's parallel jobs, and never cleared
    internal sealed class Seen
    {
        public volatile bool Met, Doubted;

        // The last shape asked about, and whether it was proved: a way's result is asked about when it's made and when it's given
        public (Shape Shape, bool Proved)? Last;
    }

    /// <summary>Opens the scope of one Boolean, or joins the one open here.</summary>
    internal static Scope Use() => AmbientScope<Seen>.Live(Innermost.Value) is null ? UseForAttempt() : default;

    /// <summary>Opens a scope of one attempt, whose curves are the Boolean's too.</summary>
    internal static Scope UseForAttempt() => new(AmbientScope<Seen>.Open(Innermost, new Seen()));

    /// <summary>Says that an attempt is stopped for a curve that ran away.</summary>
    internal static void Report()
    {
        for (var scope = AmbientScope<Seen>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Seen>.Live(scope.Parent))
        {
            scope.Value.Met = scope.Value.Doubted = true;
        }
    }

    /// <summary>Says that the Boolean's result, for a reason of its own, is one to be given only if it's proved.</summary>
    internal static void Doubt()
    {
        if (AmbientScope<Seen>.Live(Innermost.Value) is { } scope)
        {
            scope.Value.Doubted = true;
        }
    }

    /// <summary>Whether a curve ran away in the Boolean or the attempt being made here.</summary>
    internal static bool Met => AmbientScope<Seen>.Live(Innermost.Value)?.Value.Met == true;

    /// <summary>Whether the result of the Boolean being made here is given only if it's proved.</summary>
    internal static bool Doubted => AmbientScope<Seen>.Live(Innermost.Value)?.Value.Doubted == true;

    /// <summary>What <paramref name="prove"/> says of a shape, asked once for one asked about twice running.</summary>
    internal static bool IsProved(Shape shape, Func<bool> prove)
    {
        Seen? seen = AmbientScope<Seen>.Live(Innermost.Value)?.Value;
        if (seen?.Last is { } last && last.Shape.IsSame(shape))
        {
            return last.Proved;
        }
        bool proved = prove();
        if (seen is not null)
        {
            seen.Last = (shape, proved);
        }
        return proved;
    }

    /// <summary>What <see cref="Use"/> returns: disposing it ends the scope it opened, and does nothing for one it joined.</summary>
    internal readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Seen>? _scope;

        internal Scope(AmbientScope<Seen> scope) => _scope = scope;

        public void Dispose() => _scope?.End(Innermost);
    }
}
