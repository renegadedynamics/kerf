// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// The faces whose boxes fell back from the box asked, for the operation reading the box to warn of (decision 12701):
/// <c>measurement.box-fallback</c>, the faces counted and the first's reason named. A face falls back two ways. Its box is
/// coarser than asked (the whole space, where no finite bound is proved; or, for an optimal box, its loose box), which still
/// holds it. Or its box couldn't be had at all (its surface can't be evaluated where the box reads it), and it is left out of
/// its shape's box, which then may not hold it. Each opening of a box that falls back reports here as it is made
/// (<c>BoxOpening.Fallback</c>), so no box is the whole space, or open, in silence.
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="InexactFits"/> is: it flows into parallel loops and tasks started inside
/// it, and a report reaches every scope open on the flow. Unlike that one, a report made outside every scope is let go:
/// boxes are read throughout the engine, by classifiers and searches as much as by public operations, and a box is a value,
/// not an operation; the public ones that give a box (<c>CheckedBoundingBox</c>, modeling's <c>Bounds()</c>) and every
/// engine operation (<c>EngineOperation.Run</c>) open a scope. A face's box is bounded inside <see cref="About"/> that face,
/// so the reports made for one face, at whatever depth, count it once.
/// </remarks>
internal static class BoxFallbacks
{
    private static readonly AsyncLocal<AmbientScope<Recorder>?> Innermost = new();

    // The face being bounded, which reports are counted against
    private static readonly AsyncLocal<object?> Subject = new();

    /// <summary>The fallbacks reported in a scope.</summary>
    internal sealed class Recorder
    {
        // A plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        private readonly object _lock = new();
        private readonly HashSet<object> _coarser = new(ReferenceEqualityComparer.Instance);
        private readonly HashSet<object> _leftOut = new(ReferenceEqualityComparer.Instance);
        private string _coarserWhy = "", _leftOutWhy = "";

        /// <summary>How many faces fell back, either way, each once.</summary>
        public int Count
        {
            get
            {
                lock (_lock)
                {
                    return _leftOut.Count + _coarser.Count(f => !_leftOut.Contains(f));
                }
            }
        }

        /// <summary>How many faces were left out of the box (which then may not hold them).</summary>
        public int LeftOut
        {
            get
            {
                lock (_lock)
                {
                    return _leftOut.Count;
                }
            }
        }

        /// <summary>The warning (<c>measurement.box-fallback</c>) for the faces that fell back; null for none.</summary>
        public Diagnostic? Warning()
        {
            int coarser, leftOut;
            string coarserWhy, leftOutWhy;
            lock (_lock)
            {
                // A face left out is counted so, whatever else it reported
                (coarser, leftOut) = (_coarser.Count(f => !_leftOut.Contains(f)), _leftOut.Count);
                (coarserWhy, leftOutWhy) = (_coarserWhy, _leftOutWhy);
            }
            if (coarser + leftOut == 0)
            {
                return null;
            }
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string Faces(int n) => n == 1 ? "a face" : string.Create(culture, $"{n} faces");
            var parts = new List<string>();
            if (leftOut > 0)
            {
                parts.Add(string.Create(culture, $"The box may not hold the shape: {Faces(leftOut)} left out, whose box couldn't be had ({leftOutWhy})."));
            }
            if (coarser > 0)
            {
                parts.Add(string.Create(culture, $"The box may be larger than the shape: {Faces(coarser)} held by a coarser enclosure than asked, the whole space or the face's loose box ({coarserWhy})."));
            }
            return Diagnostic.Warning(Code, string.Join(" ", parts)).WithValue("faces", coarser + leftOut);
        }

        internal void Add(object subject, string why, bool leftOut)
        {
            lock (_lock)
            {
                if (leftOut)
                {
                    if (_leftOut.Count == 0)
                    {
                        _leftOutWhy = why;
                    }
                    _leftOut.Add(subject);
                }
                else
                {
                    if (_coarser.Count == 0)
                    {
                        _coarserWhy = why;
                    }
                    _coarser.Add(subject);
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

    /// <summary>
    /// Bounds <paramref name="face"/> until disposed: what is reported meanwhile is counted against it, once however often.
    /// </summary>
    public static SubjectScope About(object face)
    {
        object? outer = Subject.Value;
        Subject.Value = face;
        return new SubjectScope(outer);
    }

    /// <summary>
    /// Reports a face whose box fell back, and why, to every scope open on this flow (nothing outside them): coarser than
    /// asked, or, where <paramref name="leftOut"/>, left out of its shape's box. A box opened as a fallback reports so itself
    /// (<c>BoxOpening</c>).
    /// </summary>
    public static void Report(string why, bool leftOut = false)
    {
        // Outside any face's bounding, each report is a face of its own
        object subject = Subject.Value ?? new object();
        for (var scope = AmbientScope<Recorder>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Recorder>.Live(scope.Parent))
        {
            scope.Value.Add(subject, why, leftOut);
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

    /// <summary>What <see cref="About"/> returns: disposing it goes back to the face bounded before.</summary>
    public readonly struct SubjectScope(object? outer) : IDisposable
    {
        /// <summary>Goes back to the face bounded before.</summary>
        public void Dispose() => Subject.Value = outer;
    }
}
