// Kerf: a shape's box as far as it is known, worked out once and kept with its geometry (not a port of an OCCT file; decision 5051).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// The <see cref="ShapeBox"/> of each frozen shape at each placement it is asked at, kept with its <c>TShape</c>
/// (<see cref="MeasureOperations"/>' <c>CheckedBoundingBox</c>).
/// </summary>
/// <remarks>
/// <para>
/// A frozen <c>TShape</c>, its children and their geometry never change, so its box at a placement never changes: worked out
/// once, it is read again by every caller. Nothing is kept for a shape that isn't frozen, or inside an open working
/// overlay, where a frozen <c>TShape</c> can read as its working copy: those are worked out each time. A box whose working
/// out throws (cancelled, say) keeps nothing.
/// </para>
/// <para>
/// <b>No report escapes.</b> A box is worked out inside <see cref="BoxFallbacks.WatchAlone"/>, which hears every face that
/// falls back and passes none to the scopes open round it: the reason is kept in the value, so every reader has it, never
/// only the first (Swarf's request 66 found <c>Bounds()</c>'s warning landing on whichever reader asked first, once kept).
/// </para>
/// <para>
/// <b>Threads:</b> the table is safe between threads. A shape's entry is a list of placements whose nodes never change, read
/// and published with <c>Volatile</c>, each with four slots (optimal or not, triangulation or not) published with
/// <see cref="Interlocked.CompareExchange{T}(ref T, T, T)"/>. Two threads working out the same box at once work out the
/// same value, as it is a function of the frozen geometry and the placement alone, and the first published is kept: a box
/// worked out twice, never a different one. Placements are told apart by identity (<c>Placement.IsEqual</c>), as the
/// engine reads them; at most four are kept a shape, as for <c>ValidMemory</c>.
/// </para>
/// </remarks>
internal static class ShapeBoxes
{
    private static readonly ConditionalWeakTable<TShape, Placed> Kept = new();

    // At most this many placements of one shape: a part moved about has one a move
    private const int KeptPerShape = 4;

    /// <summary>The shape's box as far as it is known, kept where the shape is frozen.</summary>
    internal static ShapeBox Of(Shape shape, bool optimal, bool useTriangulation)
    {
        int slot = (optimal ? 1 : 0) | (useTriangulation ? 2 : 0);
        if (shape.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null)
        {
            return Compute(shape, optimal, useTriangulation);
        }

        Placed placed = Kept.GetValue(tShape, static _ => new Placed());
        Placed.Node? node = placed.Find(shape.Placement);
        if (node is not null && Volatile.Read(ref node.Slots[slot]) is { } kept)
        {
            return kept.Value;
        }

        ShapeBox box = Compute(shape, optimal, useTriangulation);
        node ??= placed.Add(shape.Placement);
        if (node is not null)
        {
            Interlocked.CompareExchange(ref node.Slots[slot], new StrongBox<ShapeBox>(box), null);
        }

        return box;
    }

    /// <summary>The box worked out: its kind from the box and from what fell back, said by the box's own reports.</summary>
    internal static ShapeBox Compute(Shape shape, bool optimal, bool useTriangulation)
    {
        (BoundingBox box, Diagnostic? fellBack) = Watched(shape, optimal, useTriangulation);
        if (ShapeBox.IsFinite(box))
        {
            return fellBack is null ? ShapeBox.Known(box) : box.IsEmpty ? ShapeBox.Unknown(fellBack) : ShapeBox.Of(box, fellBack);
        }

        Diagnostic reason = fellBack ?? Unbounded;
        if (optimal)
        {
            // The tight box isn't finite: the loose one, where that is, holds the shape all the same
            (BoundingBox loose, _) = Watched(shape, optimal: false, useTriangulation);
            if (!loose.IsEmpty && ShapeBox.IsFinite(loose))
            {
                return ShapeBox.Of(loose, reason);
            }
        }

        return ShapeBox.Unknown(reason);
    }

    // The plain box, and the kernel's warning where a face fell back, heard alone
    private static (BoundingBox Box, Diagnostic? FellBack) Watched(Shape shape, bool optimal, bool useTriangulation)
    {
        using BoxFallbacks.AloneScope watched = BoxFallbacks.WatchAlone();
        BoundingBox box = MeasureOperations.BoundingBox(shape, optimal, useTriangulation);
        return (box, watched.Recorded.Warning());
    }

    /// <summary>
    /// The reason a box that isn't finite has where no face said it fell back: the shape's geometry reaches infinity, or Kerf
    /// couldn't bound it and didn't say (a fault, as Swarf's request 68 was).
    /// </summary>
    internal static Diagnostic Unbounded { get; } = Diagnostic.Warning(BoxFallbacks.Code,
            "The box isn't finite though no face of the shape fell back: its geometry reaches infinity (a face on a whole plane, a line), or Kerf couldn't bound it and didn't say why.")
        .WithValue("faces", 0);

    private sealed class Placed
    {
        private Node? _first;

        public Node? Find(in Placement placement)
        {
            for (Node? node = Volatile.Read(ref _first); node is not null; node = node.Next)
            {
                if (node.Placement.IsEqual(placement))
                {
                    return node;
                }
            }

            return null;
        }

        // The placement's node, a new one or one another thread added meanwhile; null once the shape keeps as many as it may
        public Node? Add(Placement placement)
        {
            while (true)
            {
                Node? first = Volatile.Read(ref _first);
                if (Find(placement) is { } found)
                {
                    return found;
                }

                if ((first?.Count ?? 0) >= KeptPerShape)
                {
                    return null;
                }

                var node = new Node(placement, first);
                if (ReferenceEquals(Interlocked.CompareExchange(ref _first, node, first), first))
                {
                    return node;
                }
            }
        }

        public sealed class Node(Placement placement, Node? next)
        {
            public readonly Placement Placement = placement;
            public readonly Node? Next = next;
            public readonly int Count = (next?.Count ?? 0) + 1;
            public readonly StrongBox<ShapeBox>?[] Slots = new StrongBox<ShapeBox>?[4];
        }
    }
}
