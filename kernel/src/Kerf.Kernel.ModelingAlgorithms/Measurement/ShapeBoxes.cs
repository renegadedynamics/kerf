// Kerf: a shape's box as far as it is known, worked out once and kept with its geometry (not a port of an OCCT file; decision 2679).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// The <see cref="ShapeBox"/> of each frozen shape at each placement it is asked at, kept with its <c>TShape</c>
/// (<see cref="MeasureOperations"/>' <c>CheckedBounds</c>).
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
/// <b>Measured boxes</b> (decision 2798) are kept in the same slots: where a face fell back, the box is measured from a fine
/// mesh of the faces that did (<see cref="MeasuredBoxes"/>), each face's own box kept with that face, so a face shared by
/// several shapes is meshed once. The mesher meshes in a working overlay of its own and leaves the shape as it was, and the
/// same shape and options give the same mesh, so a box measured twice is the same box; a cancellation inside it keeps
/// nothing.
/// </para>
/// <para>
/// <b>Threads:</b> the table is safe between threads. A shape's entry is a list of placements whose nodes never change, read
/// and published with <c>Volatile</c>, each with four slots (optimal or not, triangulation or not) published with
/// <see cref="Interlocked.CompareExchange{T}(ref T, T, T)"/>. Two threads working out the same box at once work out the
/// same value, as it is a function of the frozen geometry and the placement alone, and the first published is kept: a box
/// worked out twice, never a different one. Placements are told apart by identity (<c>Placement.IsEqual</c>), as the
/// engine reads them; two placements of equal transformations built apart are two keys, as a sub-shape's box is worked
/// out through the placement's own chain. At most four are kept a shape, as for <c>ValidMemory</c>, the least recently
/// read giving way to a new one: a caller that makes a new <c>Placement</c> each time it moves a shared shape (a view
/// rebuilding a node) pushes out only its own stale keys, never fills the shape's places for good. An eviction rebuilds
/// the short list of placements and publishes it by compare-and-swap; the nodes kept share their slots with the list they
/// were in, so a box published into either is kept, and one lost in the race is only worked out again.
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
        Interlocked.CompareExchange(ref node.Slots[slot], new StrongBox<ShapeBox>(box), null);
        return box;
    }

    /// <summary>Whether the shape's box is kept at its placement (for the tests), marking it read.</summary>
    internal static bool IsKept(Shape shape, bool optimal, bool useTriangulation) =>
        shape.TShape() is { } tShape && Kept.TryGetValue(tShape, out Placed? placed) && placed.Find(shape.Placement) is { } node
        && Volatile.Read(ref node.Slots[(optimal ? 1 : 0) | (useTriangulation ? 2 : 0)]) is not null;

    /// <summary>
    /// The box worked out: its kind from the box and from what fell back, said by the box's own reports; where a face fell
    /// back, measured from a fine mesh of the faces that did, where that can be had (decision 2798).
    /// </summary>
    internal static ShapeBox Compute(Shape shape, bool optimal, bool useTriangulation)
    {
        ShapeBox here = InPlace(shape, optimal, useTriangulation);
        // Kerf (decision 83015): far from the origin the box is worked out again near it, moved back and rounded outward. A box
        // is searched for by halving a face's parameters until its points stop moving, and where they are only known to 1.5e-8
        // (100 km off) the search stopped early: boxes up to 7 mm too large on parts of 30 mm. Told by the box just worked out,
        // so a shape near the origin costs nothing more; the figure in place is kept where the shape can't be moved or the
        // box near the origin is known less well
        if (Kerf.Construction.LocalFrame.ShiftOf(here, shape) is { } shift)
        {
            ShapeBox near = InPlace(shape.MovedAsPlacement(Placement.Translation(shift)), optimal, useTriangulation);
            if (near.TryGetBox(out BoundingBox box) && !box.IsEmpty && (near.IsKnown || !here.IsKnown))
            {
                return As(near, new BoundingBox(box.Minimum - shift, box.Maximum - shift));
            }
        }

        // In place, but far enough off for its last digits to be short of the shape's points
        return here.TryGetEnclosure(out BoundingBox there) && !there.IsEmpty && there.Size.Magnitude is > 0 and var size
               && Math.Max(there.Minimum.DistanceTo(Point3D.Origin), there.Maximum.DistanceTo(Point3D.Origin)) > OutwardFactor * size
            ? As(here, there) : here;
    }

    // How many times its size a box may reach from the origin before its sides are rounded outward
    private const double OutwardFactor = 32;

    // The box with these sides, known as it was (its kind, tolerance and reason), rounded outward so that it is never short of
    // the shape: a point's coordinates are rounded where the shape is, by its placements one after another, each by a unit in
    // the last place of the largest coordinate (a turn mixes the axes) or less. Four of them hold a shape placed within a
    // placed shape within another
    private static ShapeBox As(in ShapeBox known, in BoundingBox box)
    {
        Point3D lo = box.Minimum, hi = box.Maximum;
        double reach = Math.Max(Math.Max(Math.Max(Math.Abs(lo.X), Math.Abs(hi.X)), Math.Max(Math.Abs(lo.Y), Math.Abs(hi.Y))),
                                Math.Max(Math.Abs(lo.Z), Math.Abs(hi.Z)));
        BoundingBox outward = box.Enlarged(4 * (Math.BitIncrement(reach) - reach));
        return known.Kind switch
        {
            ShapeBoxKind.Known => ShapeBox.Known(outward),
            ShapeBoxKind.Measured => ShapeBox.Measured(outward, known.Tolerance, known.Reason!),
            _ => ShapeBox.Of(outward, known.Reason!),
        };
    }

    private static ShapeBox InPlace(Shape shape, bool optimal, bool useTriangulation)
    {
        ShapeBox asked = Asked(shape, optimal, useTriangulation);
        if (asked.IsKnown || !(asked.Reason!.TryGetValue("faces", out double faces) && faces > 0))
        {
            // Known, to the bit as before; or not finite though no face fell back (a whole plane, a line): no size to measure
            return asked;
        }

        // Nothing the meshing reports reaches the scopes open round the read, as nothing the box's working out does
        using BoxFallbacks.AloneScope quiet = BoxFallbacks.WatchAlone();
        return MeasuredBoxes.Of(shape, asked, optimal, useTriangulation) ?? asked;
    }

    /// <summary>The box asked, as far as it is proven: known, an enclosure or unknown, with what fell back.</summary>
    internal static ShapeBox Asked(Shape shape, bool optimal, bool useTriangulation)
    {
        try
        {
            return AskedOrThrow(shape, optimal, useTriangulation);
        }
        catch (Exception e) when (Kerf.Engine.Foundation.Refusal.IsFailure(e))
        {
            // Kerf (decision 3036): a face or edge whose geometry won't load (a malformed file's curve) leaves the box
            // unknown, saying what failed, where it let the engine's failure out of Bounds, a member returning a result
            Diagnostic failed = Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(e);
            return ShapeBox.Unknown(Diagnostic.Warning(failed.Code, $"Part of the shape couldn't be bounded: {failed.Message}"));
        }
    }

    private static ShapeBox AskedOrThrow(Shape shape, bool optimal, bool useTriangulation)
    {
        (BoundingBox box, Diagnostic? fellBack, Diagnostic? inexact) = Watched(shape, optimal, useTriangulation);
        if (inexact is not null)
        {
            // Kerf (decision 3008): a fit kept past its tolerance on the way, which threw before 0.11, leaves the box unproven
            // (a curve on a face approximated off it bounds the face's parameters off): unknown, saying so, never a figure
            return ShapeBox.Unknown(inexact);
        }

        if (ShapeBox.IsFinite(box))
        {
            return fellBack is null ? ShapeBox.Known(box) : box.IsEmpty ? ShapeBox.Unknown(fellBack) : ShapeBox.Of(box, fellBack);
        }

        Diagnostic reason = fellBack ?? Unbounded;
        if (optimal)
        {
            // The tight box isn't finite: the loose one, where that is, holds the shape all the same
            (BoundingBox loose, _, Diagnostic? looseInexact) = Watched(shape, optimal: false, useTriangulation);
            if (looseInexact is null && !loose.IsEmpty && ShapeBox.IsFinite(loose))
            {
                return ShapeBox.Of(loose, reason);
            }
        }

        return ShapeBox.Unknown(reason);
    }

    // The plain box, the kernel's warning where a face fell back, heard alone, and the warning of a fit kept past its
    // tolerance on the way (decision 2793), watched for here as at every public boundary (decision 3008)
    private static (BoundingBox Box, Diagnostic? FellBack, Diagnostic? Inexact) Watched(Shape shape, bool optimal, bool useTriangulation)
    {
        using BoxFallbacks.AloneScope watched = BoxFallbacks.WatchAlone();
        using InexactFits.Scope fits = InexactFits.Watch();
        BoundingBox box = MeasureOperations.BoundsOrThrow(shape, optimal, useTriangulation);
        return (box, watched.Recorded.Warning(), fits.Recorded.Warning());
    }

    /// <summary>
    /// The reason a box that isn't finite has where no face said it fell back: the shape's geometry reaches infinity, or Kerf
    /// couldn't bound it and didn't say (a fault, as Swarf's request 68 was).
    /// </summary>
    internal static Diagnostic Unbounded { get; } = Diagnostic.Warning(MeasurementDiagnostics.BoxFallback,
            "The box isn't finite though no face of the shape fell back: its geometry reaches infinity (a face on a whole plane, a line), or Kerf couldn't bound it and didn't say why.")
        .WithValue("faces", 0);

    // The placements of one shape: an immutable list of at most KeptPerShape nodes, replaced whole by compare-and-swap
    private sealed class Placed
    {
        private Node? _first;

        // The clock of reads, for the least recently read
        private long _clock;

        // The placement's node, marked as read now; null where it isn't kept
        public Node? Find(in Placement placement)
        {
            for (Node? node = Volatile.Read(ref _first); node is not null; node = node.Next)
            {
                if (node.Placement.IsEqual(placement))
                {
                    Volatile.Write(ref node.Read.Value, Interlocked.Increment(ref _clock));
                    return node;
                }
            }

            return null;
        }

        // The placement's node: a new one or one another thread added meanwhile. Where the shape keeps as many as it may, the
        // least recently read gives way
        public Node Add(Placement placement)
        {
            while (true)
            {
                Node? first = Volatile.Read(ref _first);
                if (Find(placement) is { } found)
                {
                    return found;
                }

                Node? rest = first;
                if ((first?.Count ?? 0) >= KeptPerShape)
                {
                    // The others rebuilt without the least recently read, each sharing its slots and clock with the node it
                    // copies
                    Node stale = first!;
                    for (Node? n = first; n is not null; n = n.Next)
                    {
                        if (Volatile.Read(ref n.Read.Value) < Volatile.Read(ref stale.Read.Value))
                        {
                            stale = n;
                        }
                    }

                    rest = Without(first, stale);
                }

                var node = new Node(placement, rest, new StrongBox<long>(Interlocked.Increment(ref _clock)), new StrongBox<ShapeBox>?[4]);
                if (ReferenceEquals(Interlocked.CompareExchange(ref _first, node, first), first))
                {
                    return node;
                }
            }
        }

        // The list without one node, in its order
        private static Node? Without(Node? list, Node stale) =>
            list is null ? null
            : ReferenceEquals(list, stale) ? list.Next
            : new Node(list.Placement, Without(list.Next, stale), list.Read, list.Slots);

        public sealed class Node(Placement placement, Node? next, StrongBox<long> read, StrongBox<ShapeBox>?[] slots)
        {
            public readonly Placement Placement = placement;
            public readonly Node? Next = next;
            public readonly int Count = (next?.Count ?? 0) + 1;

            // When it was last read (the shape's clock), shared by its copies
            public readonly StrongBox<long> Read = read;

            // The four boxes (optimal or not, triangulation or not), shared by its copies
            public readonly StrongBox<ShapeBox>?[] Slots = slots;
        }
    }
}
