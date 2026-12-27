// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;
using System.Collections.Concurrent;
using System.Runtime.CompilerServices;

namespace Kerf.Engine.Healing.Analysis;

/// <summary>
/// Kerf (decision 88501): the distances between an edge's 3D curve and its curves on surfaces that <see cref="EdgeAnalysis"/>
/// works out (<c>MeasuredSameParameterDeviation</c> and <c>CheckSameParameter</c>), kept while a scope is open
/// (<see cref="Keep"/>): a healing asks for each edge's from every wire it is in and again in its last pass over all the edges,
/// and a read's check of its tolerances (decision 3628) asks once more; each is then read rather than worked out again.
/// </summary>
/// <remarks>
/// <para>
/// A healing edits its edges and faces in place, so nothing is kept by edge or face. A figure is a function of what
/// <see cref="Key"/> holds and nothing else: the 3D curve, the curve on the surface (null for the 3D curve's projection on a
/// plane, itself a function of the rest) and the surface, each by the object and only where it is frozen, so that it can never
/// change again; both placements by their chains of datums (none where a measure's two are the same: it is then made where the
/// geometry is defined, and scaled by its asker); both ranges to the bit; and which figure it is (the measure, or the
/// sampled one with its number of points and the edge's SameParameter flag). An edge given another curve, range, placement or
/// flag asks by another key, so no figure can be stale. The edge's and the face's tolerances aren't read by either figure.
/// </para>
/// <para>
/// A figure that couldn't be made because a point failed to evaluate isn't kept, nor is one whose working threw: each is tried
/// again, as before. A scope's table lives no longer than the scope (one healing, or one read with its healing and check), and
/// takes no more than <see cref="Most"/> figures; past it they are worked out each time.
/// </para>
/// <para>Threads: a scope flows into the parallel loops started inside it. Two threads working out one figure at once both
/// work it out, and keep the same bits.</para>
/// </remarks>
internal static class KeptDeviations
{
    /// <summary>The most figures a scope keeps.</summary>
    internal const int Most = 1 << 18;

    private static readonly AsyncLocal<AmbientScope<Table>?> Innermost = new();

    /// <summary>
    /// Opens a scope in which the figures are kept, until it is disposed; inside another, the outer one's table is used.
    /// <paramref name="most"/> is other than <see cref="Most"/> only in the tests: at 0 nothing is kept, in the scopes opened
    /// inside either.
    /// </summary>
    internal static Scope Keep(int most = Most)
        => AmbientScope<Table>.Live(Innermost.Value) is null ? new Scope(AmbientScope<Table>.Open(Innermost, new Table(most))) : default;

    /// <summary>The table of the scope open here, or null.</summary>
    internal static Table? Current => AmbientScope<Table>.Live(Innermost.Value)?.Value;

    /// <summary>One open scope; the default for one opened inside another, which ends nothing.</summary>
    internal readonly struct Scope(AmbientScope<Table>? scope) : IDisposable
    {
        /// <summary>
        /// Ends the scope and empties its table: an ended scope keeps its value (<c>AmbientScope</c>), so an execution context
        /// captured inside it and kept would otherwise hold every curve and surface measured. Nothing reads an ended scope's
        /// table, so no figure changes.
        /// </summary>
        public void Dispose()
        {
            if (scope is null)
            {
                return;
            }
            scope.End(Innermost);
            scope.Value.Clear();
        }
    }

    /// <summary>
    /// What a figure is worked out from. <paramref name="Kind"/> is <see cref="Measure"/> or <see cref="Sampled"/>'s;
    /// <paramref name="OnSurface"/> is null for the projection on a plane, whose range is then the 3D curve's.
    /// </summary>
    internal readonly record struct Key(int Kind, Curve3D Curve, Placement CurvePlaced, double First, double Last,
                                        Curve2D? OnSurface, double OnFirst, double OnLast, Surface Surface, Placement SurfacePlaced)
    {
        /// <summary>The measure on every knot span.</summary>
        internal const int Measure = 0;

        /// <summary>The figure sampled at a number of points, for an edge SameParameter or not.</summary>
        internal static int Sampled(int points, bool isSameParameter) => 1 + 2 * points + (isSameParameter ? 1 : 0);

        /// <summary>Whether none of the geometry can change again.</summary>
        internal bool IsFixed => Curve.IsFrozen && Surface.IsFrozen && OnSurface is null or { IsFrozen: true };

        // By the objects and the numbers' bits (0 and −0, and the NaNs, apart)
        public bool Equals(Key other)
            => Kind == other.Kind && ReferenceEquals(Curve, other.Curve) && ReferenceEquals(OnSurface, other.OnSurface) && ReferenceEquals(Surface, other.Surface)
               && Same(First, other.First) && Same(Last, other.Last) && Same(OnFirst, other.OnFirst) && Same(OnLast, other.OnLast)
               && CurvePlaced.IsEqual(other.CurvePlaced) && SurfacePlaced.IsEqual(other.SurfacePlaced);

        // Of everything Equals compares: a model can place one edge thousands of times, or cut one curve into as many ranges
        public override int GetHashCode()
            => HashCode.Combine(HashCode.Combine(Kind, RuntimeHelpers.GetHashCode(Curve), RuntimeHelpers.GetHashCode(OnSurface), RuntimeHelpers.GetHashCode(Surface)),
                                CurvePlaced.HashCode(), SurfacePlaced.HashCode(), BitConverter.DoubleToInt64Bits(First), BitConverter.DoubleToInt64Bits(Last),
                                BitConverter.DoubleToInt64Bits(OnFirst), BitConverter.DoubleToInt64Bits(OnLast));

        private static bool Same(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }

    /// <summary>The figures a scope keeps, each with a flag of its own: the measure's "past the bound of work", the sampled
    /// one's "every point was found".</summary>
    internal sealed class Table(int most)
    {
        private readonly ConcurrentDictionary<Key, (double Value, bool Flag)> _figures = new(concurrencyLevel: 4, capacity: 31);
        private int _count;

        // For the tests: the figures read back and those kept
        private long _read;

        internal long Read => Interlocked.Read(ref _read);

        internal int Count => Volatile.Read(ref _count);

        internal bool TryGet(in Key key, out double value, out bool flag)
        {
            bool isKept = _figures.TryGetValue(key, out (double Value, bool Flag) figure);
            (value, flag) = figure;
            if (isKept)
            {
                Interlocked.Increment(ref _read);
            }
            return isKept;
        }

        /// <summary>Lets go of the geometry, once the scope has ended.</summary>
        internal void Clear() => _figures.Clear();

        internal void Add(in Key key, double value, bool flag)
        {
            if (Volatile.Read(ref _count) < most && key.IsFixed && _figures.TryAdd(key, (value, flag)))
            {
                Interlocked.Increment(ref _count);
            }
        }
    }
}
