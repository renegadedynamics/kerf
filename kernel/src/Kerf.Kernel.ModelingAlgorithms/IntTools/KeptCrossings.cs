// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Tools;
using Kerf.Topology;

namespace Kerf.Engine.Intersection.Tools;

/// <summary>
/// The crossings of pairs of faces walked by a Boolean (<c>FaceFace.Perform</c>), kept while a scope is open (<see cref="Keep"/>):
/// a Boolean made again of the same inputs, with its crossings held apart up to four ways, mostly walks the same pairs from the
/// same start points, and reads them here instead (decision 89213).
/// </summary>
/// <remarks>
/// What is read is what a fresh walk gives, bit for bit: the walk is a function of the two faces (their frozen <c>TShape</c>s,
/// which never change again, their placements and orientations), the start points, the fuzzy value and the approximation asked
/// for, and the key is all of those, by their bits. Only splines are kept, whose copies are exact (a trimmed curve's copy may move
/// its range by a rounding), and each reader is handed copies of its own, as the Boolean goes on to change them. Nothing is kept of a
/// walk that said anything on the way, met a curve that ran away or failed, nor inside a working overlay, where a frozen
/// <c>TShape</c> can read as its working copy.
/// </remarks>
internal static class KeptCrossings
{
    private static readonly AsyncLocal<AmbientScope<Table>?> Innermost = new();

    // For the tests: pairs read back, and pairs kept, in this process
    internal static int s_read, s_kept;

    /// <summary>Opens a scope in which walked crossings are kept, until it is disposed; inside another, a part of that one.</summary>
    internal static Scope Keep() =>
        AmbientScope<Table>.Live(Innermost.Value) is null ? new Scope(AmbientScope<Table>.Open(Innermost, new Table())) : default;

    /// <summary>The table in force for a walk of these faces, or null where nothing may be kept.</summary>
    internal static Table? For(in Face first, in Face second) =>
        AmbientScope<Table>.Live(Innermost.Value)?.Value is { } table && WorkingOverlay.Current is null
        && ((Shape)first).TShape() is { IsFrozen: true } && ((Shape)second).TShape() is { IsFrozen: true } ? table : null;

    /// <summary>Two faces, as placed and oriented, and the bits of every number the walk is given.</summary>
    internal readonly struct Key(in Face first, in Face second, long[] figures) : IEquatable<Key>
    {
        private readonly Shape _first = first, _second = second;
        private readonly long[] _figures = figures;

        public bool Equals(Key other) => _first.IsSameAndOriented(other._first) && _second.IsSameAndOriented(other._second) && _figures.AsSpan().SequenceEqual(other._figures);

        public override bool Equals(object? obj) => obj is Key other && Equals(other);

        public override int GetHashCode()
        {
            var hash = new HashCode();
            hash.Add(_first.GetHashCode());
            hash.Add(_second.GetHashCode());
            foreach (long figure in _figures)
            {
                hash.Add(figure);
            }
            return hash.ToHashCode();
        }
    }

    /// <summary>The walks a scope keeps.</summary>
    internal sealed class Table
    {
        // A plain object, never a Lock (decision 2476)
        private readonly object _gate = new();
        private readonly Dictionary<Key, object> _walks = new();
        private bool _closed;

        internal object? Read(in Key key)
        {
            lock (_gate)
            {
                if (!_walks.TryGetValue(key, out object? walk))
                {
                    return null;
                }
                Interlocked.Increment(ref s_read);
                return walk;
            }
        }

        internal void Put(in Key key, object walk)
        {
            lock (_gate)
            {
                if (!_closed)
                {
                    _walks[key] = walk;
                    Interlocked.Increment(ref s_kept);
                }
            }
        }

        // An ended scope keeps its value where an execution context captured inside it is kept, so it is emptied
        internal void Close()
        {
            lock (_gate)
            {
                _closed = true;
                _walks.Clear();
            }
        }
    }

    /// <summary>What <see cref="Keep"/> returns: disposing it ends the scope it opened, and drops what it kept.</summary>
    internal readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Table>? _scope;

        internal Scope(AmbientScope<Table> scope) => _scope = scope;

        public void Dispose()
        {
            if (_scope is { } scope)
            {
                scope.Value.Close();
                scope.End(Innermost);
            }
        }
    }
}
