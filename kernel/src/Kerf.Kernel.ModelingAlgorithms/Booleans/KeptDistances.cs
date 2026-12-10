// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// The distances from points to frozen shells that the Boolean check measures (<c>BooleanVolumes.Deep</c>), kept for as long as a
/// scope is open (<see cref="Keep"/>): a check made again of the same inputs asks the same points of them, and each figure is
/// then read rather than searched for again (decision 58001, placeholder).
/// </summary>
/// <remarks>
/// <para>
/// A draft prism whose Boolean is refused is made again (decision 43002): Kerf's own Boolean of the shape and the prism, which
/// makes its result up to seven ways, each checked against the same two inputs, then their common part, checked the same, then
/// the prism run further past the shape. Each check asks how deep points of its grids lie in the inputs, and the grids are the
/// inputs' own (their boxes, their faces), so the same distances are searched for again and again: the hollow sphere's pocket
/// at (−6, 6, 0) searched 4,821 times for 1,565 distances, a third of its time. So the extrusion keeps them while it runs.
/// </para>
/// <para>
/// A figure kept is the one a fresh search gives, bit for bit, as <c>KeptVolumes</c>' volumes are (decision 7701): the search is
/// a function of the shell's <c>TShape</c>, its children and their geometry, its placement and orientation, the point and the
/// default options, and a frozen <c>TShape</c> never changes again. Nothing is read or kept for a shell that isn't frozen, nor
/// inside an open working overlay, where a frozen <c>TShape</c> can read as its working copy. A search that said anything on
/// the way (a fit kept past its tolerance, a box fallen back, a walk at its bound) isn't kept, so each search of it says it
/// again, as it did; nor is one that threw, nor one whose result carried a warning (a distance it couldn't prove the least,
/// <c>measurement.distance-unproven</c>), so it too is searched for afresh each time. What is kept is what the check reads: the
/// distance found and the least it is proved to be (decision 63001, placeholder), or that there was none.
/// </para>
/// <para>Threads: a scope flows into the parallel loops and tasks started inside it; its table is locked, and two threads
/// searching one distance at once both search, and keep the same bits.</para>
/// </remarks>
internal static class KeptDistances
{
    private static readonly AsyncLocal<AmbientScope<Table>?> Innermost = new();

    // For the tests: on this thread, the figures read back and those searched for to be kept
    [ThreadStatic]
    internal static int s_read;

    [ThreadStatic]
    internal static int s_searched;

    /// <summary>
    /// Opens a scope in which the check's distances to frozen shells are kept, until it is disposed; inside another, the
    /// outer one's table is used.
    /// </summary>
    internal static Scope Keep()
    {
        Table? outer = AmbientScope<Table>.Live(Innermost.Value)?.Value;
        Table table = outer ?? new Table();
        return new Scope(AmbientScope<Table>.Open(Innermost, table), owns: outer is null);
    }

    /// <summary>
    /// The distance from <paramref name="point"/> to <paramref name="shell"/>, as <c>shell.Distance(Vertex.VertexAt(point))</c>
    /// gives it (its value, and the least it is proved to be), kept or searched for; null where that has no value.
    /// </summary>
    internal static Reach? From(in Point3D point, Shell shell)
    {
        Shape shape = shell.AsShape();
        if (AmbientScope<Table>.Live(Innermost.Value)?.Value is not { } table || shape.TShape() is not { IsFrozen: true }
            || WorkingOverlay.Current is not null)
        {
            return Searched(point, shell, out _);
        }

        var key = new Key(shape, point);
        lock (table.Gate)
        {
            if (table.Figures.TryGetValue(key, out Reach? kept))
            {
                s_read++;
                return kept;
            }
        }

        s_searched++;
        using InexactFits.Scope fits = InexactFits.Watch();
        using BoxFallbacks.Scope boxes = BoxFallbacks.Watch();
        using WalkBounds.Scope walks = WalkBounds.Watch();
        Reach? found = Searched(point, shell, out bool warned);
        if (!warned && fits.Recorded.Count == 0 && boxes.Recorded.Count == 0 && walks.Recorded.Warning() is null)
        {
            lock (table.Gate)
            {
                table.Figures[key] = found;
            }
        }
        return found;
    }

    // Whether the search's result warned too: a figure the search says it couldn't prove is searched for again each time
    private static Reach? Searched(in Point3D point, Shell shell, out bool warned)
    {
        Result<DistanceResult> result = shell.Distance(Vertex.VertexAt(point));
        warned = result.IsSuccess && !result.Diagnostics.IsEmpty;
        return Reach.Of(result);
    }

    /// <summary>
    /// A distance as its search found it (<see cref="Found"/>, the value) and the least it is proved to be (<see cref="Least"/>):
    /// the value less its uncertainty, and no more than the bound a warning that it isn't proved gives (decision 63001,
    /// placeholder). The truth lies between the two.
    /// </summary>
    internal readonly record struct Reach(double Found, double Least)
    {
        /// <summary>What a distance's result says, or null where it has no value.</summary>
        internal static Reach? Of(Result<DistanceResult> result)
        {
            if (!result.TryGetValue(out DistanceResult? distance))
            {
                return null;
            }
            double least = distance!.Value - distance.Uncertainty;
            foreach (Diagnostic warning in result.Diagnostics)
            {
                // Decisions 2736 and 2792: the bound the search did prove, 0 where it doesn't say
                if (warning.Code == MeasurementDiagnostics.DistanceUnproven)
                {
                    least = Math.Min(least, warning.TryGetValue("lower", out double lower) ? lower : 0);
                }
            }
            return new Reach(distance.Value, least);
        }
    }

    /// <summary>The figures a scope keeps.</summary>
    internal sealed class Table
    {
        // A plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        internal object Gate { get; } = new();

        internal Dictionary<Key, Reach?> Figures { get; } = new(KeyComparer.Instance);
    }

    /// <summary>A shell, as placed and oriented, and a point, by its coordinates' bits.</summary>
    internal readonly struct Key(in Shape shell, in Point3D point)
    {
        public Shape Shell { get; } = shell;

        public long X { get; } = BitConverter.DoubleToInt64Bits(point.X);

        public long Y { get; } = BitConverter.DoubleToInt64Bits(point.Y);

        public long Z { get; } = BitConverter.DoubleToInt64Bits(point.Z);
    }

    // The same TShape, placement and orientation (IsSameAndOriented), and the same bits of the point
    private sealed class KeyComparer : IEqualityComparer<Key>
    {
        public static KeyComparer Instance { get; } = new();

        public bool Equals(Key a, Key b) => a.X == b.X && a.Y == b.Y && a.Z == b.Z && a.Shell.IsSameAndOriented(b.Shell);

        public int GetHashCode(Key key) => HashCode.Combine(key.Shell.GetHashCode(), key.X, key.Y, key.Z);
    }

    /// <summary>What <see cref="Keep"/> returns: disposing it ends the scope.</summary>
    internal readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Table>? _scope;

        // Whether the table is this scope's own, not an outer one's it keeps in
        private readonly bool _owns;

        internal Scope(AmbientScope<Table> scope, bool owns)
        {
            _scope = scope;
            _owns = owns;
        }

        /// <summary>The figures its table holds now.</summary>
        internal int Count
        {
            get
            {
                if (_scope is null)
                {
                    return 0;
                }
                lock (_scope.Value.Gate)
                {
                    return _scope.Value.Figures.Count;
                }
            }
        }

        /// <summary>
        /// Ends the scope, wherever it is disposed, and, where the table is its own, empties it: an ended scope keeps its value
        /// (<c>AmbientScope</c>), so an execution context captured inside it and kept would otherwise keep the table, and with it
        /// the shells' <c>TShape</c>s; nothing reads an ended scope's table, so emptying it changes no figure.
        /// </summary>
        public void Dispose()
        {
            if (_scope is null)
            {
                return;
            }
            _scope.End(Innermost);
            if (_owns)
            {
                lock (_scope.Value.Gate)
                {
                    _scope.Value.Figures.Clear();
                }
            }
        }
    }
}
