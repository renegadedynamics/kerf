// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// The faces whose boxes fell back to a coarser enclosure because their surface can't be evaluated where the box's search
/// would read it (an offset whose normal isn't defined there: a turned line's apex), for the operation reading the box to
/// warn of (decision 12701). The box stays an enclosure, never short, but it is coarser than asked, so it is said:
/// <c>measurement.box-fallback</c>, the faces counted and the worst named.
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="InexactFits"/> is: it flows into parallel loops and tasks started inside
/// it, and a report reaches every scope open on the flow. Unlike that one, a report made outside every scope is let go:
/// boxes are read throughout the engine, by classifiers and searches as much as by public operations, and a box is a value,
/// not an operation; the public ones that give a box (<c>CheckedBoundingBox</c>, modeling's <c>Bounds()</c>) and every
/// engine operation (<c>EngineOperation.Run</c>) open a scope.
/// </remarks>
internal static class BoxFallbacks
{
    private static readonly AsyncLocal<AmbientScope<Recorder>?> Innermost = new();

    /// <summary>The fallbacks reported in a scope.</summary>
    internal sealed class Recorder
    {
        // A plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        private readonly object _lock = new();

        /// <summary>How many faces fell back.</summary>
        public int Count { get; private set; }

        /// <summary>Why the first fell back, in a few words.</summary>
        public string Why { get; private set; } = "";

        /// <summary>The warning (<c>measurement.box-fallback</c>) for the faces that fell back; null for none.</summary>
        public Diagnostic? Warning()
        {
            if (Count == 0)
            {
                return null;
            }
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string faces = Count == 1 ? "a face's" : string.Create(culture, $"{Count} faces'");
            return Diagnostic.Warning(Code, string.Create(culture,
                    $"The box may be larger than the shape: {faces} surface couldn't be evaluated where the box's search reads it ({Why}), so the box holds the face by a coarser enclosure, its loose box or the whole space."))
                .WithValue("faces", Count);
        }

        internal void Add(string why)
        {
            lock (_lock)
            {
                if (Count++ == 0)
                {
                    Why = why;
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

    /// <summary>Reports a face whose box fell back, and why, to every scope open on this flow; nothing outside them.</summary>
    public static void Report(string why)
    {
        for (var scope = AmbientScope<Recorder>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Recorder>.Live(scope.Parent))
        {
            scope.Value.Add(why);
        }
    }

    /// <summary>The code of the warning: <c>measurement.box-fallback</c>.</summary>
    public static readonly DiagnosticCode Code = new("measurement.box-fallback");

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
