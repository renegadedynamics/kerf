// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// The volumes of frozen shapes integrated with the default options (adaptive to 1e-6, decision 1879), kept with their
/// <c>TShape</c>s in the shape's own frame: at no placement, forward (decisions 2000 and 3020). Whoever measures such a shape
/// with those options keeps the figure, and whoever asks for it again reads it: the Boolean check
/// (<c>BooleanVolumes.VolumeOf</c>), and <see cref="MeasureOperations"/>' <c>IntegrateVolume</c> for a shape at no placement,
/// forward, which is the same integration of the same faces, so the same bits, except where a parallel integration is in force
/// (<see cref="ParallelVolumes"/>), which a caller may want to see done.
/// </summary>
/// <remarks>
/// A frozen <c>TShape</c>, its children and their geometry never change again, and the integration is a function of them and
/// the options, so a figure kept is the one a fresh integration gives. Nothing is read or kept inside an open working overlay,
/// where a frozen <c>TShape</c> can read as its working copy, nor for a shape that isn't frozen. A figure that couldn't be
/// confirmed throws and isn't kept, so it's measured again, and throws again, each time it's asked; nor is one whose
/// integration kept a fit past its tolerance, so each reader is warned of it (decision 3010).
/// <para>Threads: the table is safe between threads, and a figure is published whole (<see cref="Volatile"/>); two threads
/// measuring one shape at once both measure it, and keep the same bits.</para>
/// </remarks>
internal static class KeptVolumes
{
    /// <summary>The options whose figures are kept: the default ones, which Kerf.Modeling and the Boolean check measure with.</summary>
    internal static readonly MassOptions Options = MassOptions.Default;

    private static readonly ConditionalWeakTable<TShape, Kept> Table = new();

    // For the tests: on this thread, the figures read back and those measured to be kept
    [ThreadStatic]
    internal static int s_read;

    [ThreadStatic]
    internal static int s_measured;

    /// <summary>
    /// Whether <paramref name="options"/> are <see cref="Options"/>: the default tolerance and choices, and threads as the
    /// scope says. A caller that asks for the faces on several threads, or on one, is given an integration so.
    /// </summary>
    internal static bool Keeps(MassOptions? options) => options is null || options == Options;

    /// <summary>
    /// The volume of <paramref name="shape"/>, which is in its own frame (no placement, forward), integrated with
    /// <paramref name="options"/>, which <see cref="Keeps"/>, by <paramref name="integrate"/> if it isn't kept, and kept.
    /// </summary>
    internal static double AtHome(in Shape shape, MassOptions? options, Func<Shape, MassOptions?, double> integrate)
    {
        if (shape.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null)
        {
            return integrate(shape, options);
        }
        Kept kept = Table.GetValue(tShape, static _ => new Kept());
        if (Volatile.Read(ref kept.Home) is { } home)
        {
            s_read++;
            return home.Volume;
        }
        s_measured++;
        double volume = Measured(shape, options, integrate, out bool inexact);
        if (!inexact)
        {
            // Whether its faces could need closing is read with it, at a fraction of its cost, so the public measure of a
            // Boolean's result, whose check kept its figure, reads that too (decision 90401, placeholder)
            Volatile.Write(ref kept.Home, new Figure(volume, EdgeStrips.MayNeedClosing(shape, volume)));
        }
        return volume;
    }

    /// <summary>
    /// <see cref="EdgeStrips.MayNeedClosing"/> of <paramref name="shape"/>, in its own frame, whose faces measured
    /// <paramref name="faces"/>: kept with that figure where it is, read from the shape otherwise.
    /// </summary>
    internal static bool MayNeedClosingAtHome(in Shape shape, double faces)
    {
        if (shape.TShape() is { IsFrozen: true } tShape && WorkingOverlay.Current is null && Table.TryGetValue(tShape, out Kept? kept)
            && Volatile.Read(ref kept.Home) is { } home && home.Volume == faces)
        {
            return home.MayNeedClosing;
        }
        return EdgeStrips.MayNeedClosing(shape, faces);
    }

    /// <summary>
    /// What closes the faces of <paramref name="shape"/>, in its own frame, across their edges' tolerances (decision 90401,
    /// placeholder), for <see cref="MeasureOperations"/>' public <c>IntegrateVolume</c>: computed by <paramref name="close"/>
    /// from the faces' figure <paramref name="faces"/> if it isn't kept, and kept beside that figure, which the Boolean check
    /// keeps and reads without it. Where the faces don't close at all it throws, and nothing is kept.
    /// </summary>
    internal static double ClosureAtHome(in Shape shape, MassOptions? options, double faces, Func<Shape, MassOptions?, double, double> close)
    {
        if (shape.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null)
        {
            return close(shape, options, faces);
        }
        Kept kept = Table.GetValue(tShape, static _ => new Kept());
        if (Volatile.Read(ref kept.Closure) is { } closure && closure.Faces == faces)
        {
            return closure.Volume;
        }
        double volume = close(shape, options, faces);
        Volatile.Write(ref kept.Closure, new Closed(faces, volume));
        return volume;
    }

    /// <summary>
    /// The volume <see cref="OfCheck"/> keeps for <paramref name="shape"/>, if it is kept: at a rigid placement, forward or
    /// reversed, its <c>TShape</c>'s in its own frame, signed; false, measuring nothing, if it isn't (lane volchk's split check,
    /// decision 3139, which needs only a scale where nothing is kept).
    /// </summary>
    internal static bool TryKept(in Shape shape, out double volume)
    {
        volume = 0;
        if (shape.Placement.Transform.ScaleFactor != 1.0 || shape.Orientation is not (Orientation.Forward or Orientation.Reversed)
            || shape.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null
            || !Table.TryGetValue(tShape, out Kept? kept) || Volatile.Read(ref kept.Home) is not { } home)
        {
            return false;
        }
        volume = shape.Orientation == Orientation.Reversed ? -home.Volume : home.Volume;
        return true;
    }

    /// <summary>
    /// The volume the Boolean check takes for <paramref name="shape"/> (decision 3020): at a rigid placement, forward or
    /// reversed, the volume of its <c>TShape</c> in its own frame, negative where it's reversed, kept; a volume doesn't change
    /// under a motion. At a placement with a scale or a mirror, or another orientation, the shape as placed, kept for up to
    /// four such placements of a <c>TShape</c> as before (decision 2000).
    /// </summary>
    internal static double OfCheck(in Shape shape)
    {
        if (shape.Placement.Transform.ScaleFactor == 1.0 && shape.Orientation is Orientation.Forward or Orientation.Reversed)
        {
            Shape home = shape.Located(new Placement()).Oriented(Orientation.Forward);
            double volume = AtHome(home, Options, MeasureOperations.IntegratedVolume);
            return shape.Orientation == Orientation.Reversed ? -volume : volume;
        }
        if (shape.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null)
        {
            return MeasureOperations.IntegratedVolume(shape, Options);
        }
        Kept kept = Table.GetValue(tShape, static _ => new Kept());
        if (kept.TryGet(shape, out double placed))
        {
            s_read++;
            return placed;
        }
        s_measured++;
        placed = Measured(shape, Options, MeasureOperations.IntegratedVolume, out bool inexact);
        if (!inexact)
        {
            kept.Add(shape, placed);
        }
        return placed;
    }

    // Kerf (decision 3010): a figure whose integration kept a fit past its tolerance (decision 2793) is that call's, with
    // its warning, and isn't kept, so whoever asks again measures it again and is warned too, never handed the figure
    // silently. Watched for here only where a scope is open already: where none is, the fit is refused, as it was, and
    // nothing is kept either
    private static double Measured(in Shape shape, MassOptions? options, Func<Shape, MassOptions?, double> integrate, out bool inexact)
    {
        if (!InexactFits.IsWatched)
        {
            inexact = false;
            return integrate(shape, options);
        }

        using InexactFits.Scope fits = InexactFits.Watch();
        double volume = integrate(shape, options);
        inexact = fits.Recorded.Count > 0;
        return volume;
    }

    // At most this many placements with a scale or a mirror, and orientations other than forward and reversed, of one TShape
    private const int PlacedPerShape = 4;

    private sealed record Figure(double Volume, bool MayNeedClosing);

    // The closure's figure, and the faces' figure it closed (the same bits wherever it's kept)
    private sealed record Closed(double Faces, double Volume);

    // A TShape's figures: its own frame's, and a list of placed ones whose nodes never change, read and published with
    // Volatile, so a reader sees whole nodes; two threads keeping one at once can lose one, which is only a volume measured again
    private sealed class Kept
    {
        public Figure? Home;
        public Closed? Closure;
        private Node? _first;

        public bool TryGet(in Shape shape, out double volume)
        {
            for (Node? node = Volatile.Read(ref _first); node is not null; node = node.Next)
            {
                if (node.Orientation == shape.Orientation && node.Placement.IsEqual(shape.Placement))
                {
                    volume = node.Volume;
                    return true;
                }
            }
            volume = 0;
            return false;
        }

        public void Add(in Shape shape, double volume)
        {
            Node? first = Volatile.Read(ref _first);
            if ((first?.Count ?? 0) < PlacedPerShape)
            {
                Volatile.Write(ref _first, new Node(shape.Placement, shape.Orientation, volume, first));
            }
        }

        private sealed class Node(Placement placement, Orientation orientation, double volume, Node? next)
        {
            public readonly Placement Placement = placement;
            public readonly Orientation Orientation = orientation;
            public readonly double Volume = volume;
            public readonly Node? Next = next;
            public readonly int Count = (next?.Count ?? 0) + 1;
        }
    }
}
