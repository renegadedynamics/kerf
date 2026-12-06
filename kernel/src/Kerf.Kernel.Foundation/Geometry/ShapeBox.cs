// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf.Geometry;

/// <summary>What is known of a shape's box (<see cref="ShapeBox.Kind"/>).</summary>
public enum ShapeBoxKind
{
    /// <summary>The box asked, finite (or empty, for a shape with nothing to bound), with nothing fallen back.</summary>
    Known,

    /// <summary>
    /// A finite box that holds the shape, larger than the box asked by an amount nobody knows: a face was held by a coarser
    /// enclosure (its loose box), or the tight box wasn't finite and the loose one is. Not a size.
    /// </summary>
    Enclosure,

    /// <summary>No finite box is known to hold the shape: its box is the whole space, or open on a side.</summary>
    Unknown,
}

/// <summary>
/// A shape's box as far as it is known (decision 5051): <see cref="ShapeBoxKind.Known"/>, only an
/// <see cref="ShapeBoxKind.Enclosure"/>, or <see cref="ShapeBoxKind.Unknown"/>, with the reason where it isn't known. An
/// unknown box is never a figure: its size is asked of <see cref="Box"/>, which throws where it isn't known.
/// </summary>
/// <remarks>
/// <para>
/// Kerf gives a face it can't bound tightly a coarser box that still holds it (decision 12701): its loose box, or the whole
/// space (±1e100) where nothing finite is proved, as for a damaged face with an edge it can't read (decision 12602) or a
/// spline continued through a zero of its weight. Read as a size, the whole space would make a through hole 3.5e100 long
/// or a mesh 3.5e97 coarse, and a box larger than the shape by an unknown amount is no size either. So the box is given
/// with what is known of it, and <see cref="Reason"/> says why it isn't known, with the kernel's code
/// <c>measurement.box-fallback</c>.
/// </para>
/// <para>
/// The kernel's <c>CheckedBoundingBox</c> and Kerf.Modeling's <c>CheckedBounds</c> give one, worked out once for a shape's
/// geometry at its placement and kept with it, as the geometry never changes. Reading it raises nothing into any ambient
/// scope: the reason is in the value, for every reader alike.
/// </para>
/// <para><c>default(ShapeBox)</c> is a known empty box. Equality is exact: the kind, the box and the reason (by the
/// diagnostic's own equality).</para>
/// </remarks>
public readonly struct ShapeBox : IEquatable<ShapeBox>
{
    private readonly BoundingBox _box;

    private ShapeBox(ShapeBoxKind kind, BoundingBox box, Diagnostic? reason)
    {
        Kind = kind;
        _box = box;
        Reason = reason;
    }

    /// <summary>A known box: <paramref name="box"/>, finite or empty.</summary>
    /// <exception cref="ArgumentException"><paramref name="box"/> isn't finite.</exception>
    internal static ShapeBox Known(BoundingBox box) =>
        IsFinite(box) ? new(ShapeBoxKind.Known, box, null) : throw new KernelArgumentException("A known box is finite.", nameof(box));

    /// <summary>A finite box that holds the shape but may be larger than it, and why.</summary>
    /// <exception cref="ArgumentException"><paramref name="box"/> is empty or isn't finite, or <paramref name="reason"/> isn't a
    /// warning.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="reason"/> is null.</exception>
    internal static ShapeBox Of(BoundingBox box, Diagnostic reason)
    {
        if (box.IsEmpty || !IsFinite(box))
        {
            throw new KernelArgumentException("An enclosure is a finite box that isn't empty.", nameof(box));
        }

        return new(ShapeBoxKind.Enclosure, box, Checked(reason));
    }

    /// <summary>A box that isn't known, and why.</summary>
    /// <exception cref="ArgumentException"><paramref name="reason"/> isn't a warning.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="reason"/> is null.</exception>
    internal static ShapeBox Unknown(Diagnostic reason) => new(ShapeBoxKind.Unknown, default, Checked(reason));

    /// <summary>What is known of the box.</summary>
    public ShapeBoxKind Kind { get; }

    /// <summary>Whether the box is known (<see cref="ShapeBoxKind.Known"/>).</summary>
    public bool IsKnown => Kind == ShapeBoxKind.Known;

    /// <summary>
    /// Why the box isn't known, a warning with the code <c>measurement.box-fallback</c>; null where it is. Where Kerf held a
    /// face by a coarser enclosure it is the kernel's own warning, whose value <c>faces</c> counts them; where the box isn't
    /// finite though no face fell back (the shape's geometry reaches infinity: a face on a whole plane, a line), it says
    /// so, and <c>faces</c> is 0.
    /// </summary>
    public Diagnostic? Reason { get; }

    /// <summary>The box, where it is known (empty for a shape with nothing to bound).</summary>
    /// <exception cref="InvalidOperationException">The box isn't known; its diagnostic, through
    /// <see cref="Diagnostic.FromException"/>, is <c>measurement.box-unknown</c>, saying why.</exception>
    public BoundingBox Box => IsKnown ? _box : throw NotKnown("its size isn't known");

    /// <summary>
    /// A finite box that holds the shape: the box where it is known, else the enclosure. For a reader that needs only
    /// that (how far is far enough), never a size or a place, which are <see cref="Box"/>.
    /// </summary>
    /// <exception cref="InvalidOperationException">No finite box is known to hold the shape (<see cref="ShapeBoxKind.Unknown"/>);
    /// its diagnostic is <c>measurement.box-unknown</c>, saying why.</exception>
    public BoundingBox Enclosure => Kind != ShapeBoxKind.Unknown ? _box : throw NotKnown("no finite box is known to hold it");

    /// <summary>The box, where it is known.</summary>
    public bool TryGetBox(out BoundingBox box)
    {
        box = IsKnown ? _box : default;
        return IsKnown;
    }

    /// <summary>A finite box that holds the shape (<see cref="Enclosure"/>), where one is known.</summary>
    public bool TryGetEnclosure(out BoundingBox box)
    {
        bool has = Kind != ShapeBoxKind.Unknown;
        box = has ? _box : default;
        return has;
    }

    /// <summary>The code of the failure a box that isn't known gives where its size is asked: <c>measurement.box-unknown</c>,
    /// public as the kernel's <c>MeasureOperations.BoxUnknown</c>, beside the other measurement codes.</summary>
    internal static DiagnosticCode UnknownCode { get; } = new("measurement.box-unknown");

    /// <inheritdoc/>
    public bool Equals(ShapeBox other) => Kind == other.Kind && _box == other._box && Equals(Reason, other.Reason);

    /// <inheritdoc/>
    public override bool Equals(object? obj) => obj is ShapeBox other && Equals(other);

    /// <inheritdoc/>
    public override int GetHashCode() => HashCode.Combine(Kind, _box, Reason);

    /// <summary>Exact equality.</summary>
    public static bool operator ==(ShapeBox left, ShapeBox right) => left.Equals(right);

    /// <summary>Exact inequality.</summary>
    public static bool operator !=(ShapeBox left, ShapeBox right) => !left.Equals(right);

    /// <inheritdoc/>
    public override string ToString() => Kind switch
    {
        ShapeBoxKind.Known => $"ShapeBox(known: {_box})",
        ShapeBoxKind.Enclosure => $"ShapeBox(enclosure only: {_box}; {Reason!.Message})",
        _ => $"ShapeBox(unknown; {Reason!.Message})",
    };

    // Every side finite: an open side reads ±1e100, past half of Tolerances.Infinite
    internal static bool IsFinite(in BoundingBox box) =>
        box.IsEmpty || !box.IsInfinite && double.IsFinite(box.Min.X) && double.IsFinite(box.Min.Y) && double.IsFinite(box.Min.Z)
                       && double.IsFinite(box.Max.X) && double.IsFinite(box.Max.Y) && double.IsFinite(box.Max.Z);

    private static Diagnostic Checked(Diagnostic reason)
    {
        KernelArgumentNullException.ThrowIfNull(reason);
        return reason.IsError ? throw new KernelArgumentException("The reason is a warning.", nameof(reason)) : reason;
    }

    private BoxUnknownException NotKnown(string what) =>
        new(Diagnostic.Error(UnknownCode, $"The shape's box isn't known, so {what}: {Reason!.Message}"));
}
