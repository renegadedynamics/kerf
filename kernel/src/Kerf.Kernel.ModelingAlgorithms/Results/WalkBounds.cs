// Kerf: the intersection walks that went to their bound of points, for the operation running them to warn of (decision 51003,
// placeholder). Not a port of an OCCT file.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Foundation;

/// <summary>
/// The walks along an intersection line (<c>IntWalk_PWalking</c>) that went to their bound of 250,000 points without seeing
/// their line close, for the operation running them to warn of: <c>geometry.walk-at-bound</c> (decision 51003, placeholder).
/// Such a walk went round its line again and again, or along one far longer than its step; where it came back on its own
/// start it is cut to its first round, and where it didn't it is kept as OCCT keeps it, a line that everything after it is
/// slow on. Either way the operation says so.
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="BoxFallbacks"/> is: it flows into the parallel loops and tasks started inside
/// it, and a report reaches every scope open on the flow; one made outside every scope is let go (a walk run by a test or a
/// tool of its own). Every engine operation opens one (<c>EngineOperation.Run</c>).
/// </remarks>
internal static class WalkBounds
{
    private static readonly AsyncLocal<AmbientScope<Recorder>?> Innermost = new();

    /// <summary>The walks at their bound reported in a scope.</summary>
    internal sealed class Recorder
    {
        // A plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        private readonly object _lock = new();
        private int _cut;
        private int _kept;

        /// <summary>The warning (<c>geometry.walk-at-bound</c>), with the walks cut and kept as its values; null for none.</summary>
        public Diagnostic? Warning()
        {
            int cut, kept;
            lock (_lock)
            {
                (cut, kept) = (_cut, _kept);
            }
            if (cut + kept == 0)
            {
                return null;
            }
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string walks = cut + kept == 1 ? "An intersection's walk" : string.Create(culture, $"{cut + kept} intersection walks");
            string what = (cut, kept) switch
            {
                (_, 0) => "it came back on its own start, and was cut to its first round and closed there",
                (0, _) => "it didn't come back on its own start, and was kept so: a line far longer than it should be, which the result may be wrong or slow on",
                _ => string.Create(culture, $"{cut} came back on their own start and were cut to their first round, and {kept} didn't and were kept so: a line far longer than it should be, which the result may be wrong or slow on"),
            };
            return Diagnostic.Warning(GeometryDiagnostics.WalkAtBound, string.Create(culture,
                    $"{walks} went to the bound of 250,000 points without seeing the line close; {what}."))
                .WithValue("cut", cut)
                .WithValue("kept", kept);
        }

        internal void Add(bool cut)
        {
            lock (_lock)
            {
                if (cut)
                {
                    _cut++;
                }
                else
                {
                    _kept++;
                }
            }
        }
    }

    /// <summary>Opens a scope that records what's reported inside it until it is disposed.</summary>
    public static Scope Watch()
    {
        var recorder = new Recorder();
        return new Scope(AmbientScope<Recorder>.Open(Innermost, recorder), recorder);
    }

    /// <summary>Reports a walk that went to its bound, and whether it was cut to its first round, to every scope open on this flow.</summary>
    public static void Report(bool cut)
    {
        ScopeReports.Made();
        for (var scope = AmbientScope<Recorder>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Recorder>.Live(scope.Parent))
        {
            scope.Value.Add(cut);
        }
    }

    /// <summary>What <see cref="Watch"/> returns: its recorder, and disposing it ends the scope.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Recorder>? _scope;

        internal Scope(AmbientScope<Recorder> scope, Recorder recorder)
        {
            _scope = scope;
            Recorded = recorder;
        }

        /// <summary>What was reported in the scope.</summary>
        public Recorder Recorded { get; }

        /// <summary>Ends the scope, wherever it is disposed.</summary>
        public void Dispose() => _scope?.End(Innermost);
    }
}
