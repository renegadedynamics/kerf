// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// The faces whose boxes fell back from the box asked, for the operation reading the box to warn of (decision 2977):
/// <c>measurement.box-fallback</c>, the faces counted and the first's reason named. A face's box falls back to a coarser
/// enclosure that still holds it: the whole space, where no finite bound is proved (a continuation through a zero of its
/// weight, a surface that can't be evaluated where its box reads it), or, for an optimal box, its loose box. Never a box
/// short of its face: a box is read throughout the engine with no scope to say a shortfall to. Each opening of a box that
/// falls back reports here as it is made (<c>BoxOpening.Fallback</c>), so no box is the whole space, or open, in silence.
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="InexactFits"/> is: it flows into parallel loops and tasks started inside
/// it, and a report reaches every scope open on the flow. Unlike that one, a report made outside every scope is let go:
/// boxes are read throughout the engine, by classifiers and searches as much as by public operations, and a box is a value,
/// not an operation; the public ones that give a box (<c>CheckedBounds</c>, modeling's <c>Bounds()</c>) and every
/// engine operation (<c>EngineOperation.Run</c>) open a scope. A face's box is bounded inside <see cref="About"/> that face,
/// so the reports made for one face, at whatever depth, count it once; the face being bounded is the thread's (decision
/// 46006), as a face is bounded on one thread from end to end.
/// </remarks>
internal static class BoxFallbacks
{
    private static readonly AsyncLocal<AmbientScope<Recorder>?> Innermost = new();

    // The face being bounded on this thread, which reports are counted against. Kerf (decision 46006): a thread's, not the
    // flow's: a face is bounded on one thread from end to end (the bounding starts no parallel loop or task, and nothing in
    // it waits to resume elsewhere), so the face a report finds is the one the flow's value held, and setting it costs a
    // field's write where an AsyncLocal's copied the execution context twice a face, about 12% of a Boolean check's
    // samples. A report on a thread bounding no face finds none, as a flow outside every face's bounding did
    [ThreadStatic]
    private static object? s_subject;

    /// <summary>The fallbacks reported in a scope.</summary>
    internal sealed class Recorder
    {
        // A plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        private readonly object _lock = new();
        private readonly HashSet<object> _faces = new(ReferenceEqualityComparer.Instance);
        private string _why = "";

        /// <summary>How many faces fell back, each once.</summary>
        public int Count
        {
            get
            {
                lock (_lock)
                {
                    return _faces.Count;
                }
            }
        }

        /// <summary>The warning (<c>measurement.box-fallback</c>) for the faces that fell back; null for none.</summary>
        public Diagnostic? Warning()
        {
            int count;
            string why;
            lock (_lock)
            {
                (count, why) = (_faces.Count, _why);
            }
            if (count == 0)
            {
                return null;
            }
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string faces = count == 1 ? "a face" : string.Create(culture, $"{count} faces");
            return Diagnostic.Warning(Code, string.Create(culture,
                    $"The box may be larger than the shape: {faces} held by a coarser enclosure than asked, the whole space or the face's loose box ({why})."))
                .WithValue("faces", count);
        }

        internal void Add(object face, string why)
        {
            lock (_lock)
            {
                if (_faces.Count == 0)
                {
                    _why = why;
                }
                _faces.Add(face);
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
    /// Opens a scope that records what's reported inside it, and passes none of it to the scopes open round it, until it is
    /// disposed: for a box worked out once and kept with its shape (<see cref="Kerf.Geometry.ShapeBox"/>, decision 2679),
    /// whose reason goes with the value to every reader, never as a report to whichever reader asked first. No face is
    /// being bounded inside it; the flow's own scope and face come back when it is disposed.
    /// </summary>
    public static AloneScope WatchAlone()
    {
        var recorder = new Recorder();
        var scope = new AmbientScope<Recorder>(recorder, null);
        var outer = (Innermost.Value, s_subject);
        Innermost.Value = scope;
        s_subject = null;
        return new AloneScope(scope, recorder, outer.Item1, outer.Item2);
    }

    /// <summary>
    /// Bounds <paramref name="face"/> until disposed: what is reported meanwhile is counted against it, once however often.
    /// </summary>
    public static SubjectScope About(object face)
    {
        object? outer = s_subject;
        s_subject = face;
        return new SubjectScope(outer);
    }

    /// <summary>
    /// Reports a face whose box fell back to a coarser enclosure, and why, to every scope open on this flow (nothing outside
    /// them). A box opened as a fallback reports so itself (<c>BoxOpening</c>).
    /// </summary>
    public static void Report(string why)
    {
        ScopeReports.Made();
        // Outside any face's bounding, each report is a face of its own
        object subject = s_subject ?? new object();
        for (var scope = AmbientScope<Recorder>.Live(Innermost.Value); scope is not null; scope = AmbientScope<Recorder>.Live(scope.Parent))
        {
            scope.Value.Add(subject, why);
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

    /// <summary>What <see cref="WatchAlone"/> returns: its recorder, and disposing it ends the scope and puts back the flow's own.</summary>
    public readonly struct AloneScope : IDisposable
    {
        private readonly AmbientScope<Recorder> _scope;
        private readonly AmbientScope<Recorder>? _outer;
        private readonly object? _subject;

        internal AloneScope(AmbientScope<Recorder> scope, Recorder recorder, AmbientScope<Recorder>? outer, object? subject)
        {
            _scope = scope;
            _outer = outer;
            _subject = subject;
            Recorded = recorder;
        }

        /// <summary>What was reported in the scope.</summary>
        public Recorder Recorded { get; }

        /// <summary>Ends the scope everywhere, and puts back the flow's own scope and face where this flow is in it.</summary>
        public void Dispose()
        {
            bool here = ReferenceEquals(Innermost.Value, _scope);
            _scope.End(Innermost);
            if (here)
            {
                Innermost.Value = _outer;
                s_subject = _subject;
            }
        }
    }

    /// <summary>What <see cref="About"/> returns: disposing it goes back to the face bounded before.</summary>
    public readonly struct SubjectScope(object? outer) : IDisposable
    {
        /// <summary>Goes back to the face bounded before.</summary>
        public void Dispose() => s_subject = outer;
    }
}
