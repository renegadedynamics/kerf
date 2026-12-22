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

    /// <summary>
    /// The box measured from a fine mesh where the box asked fell back (decision 2798): a size to within
    /// <see cref="ShapeBox.Tolerance"/> on each side, holding the shape, said as such by <see cref="ShapeBox.Reason"/>.
    /// </summary>
    Measured,
}

/// <summary>
/// A shape's box as far as it is known (decision 2679): <see cref="ShapeBoxKind.Known"/>,
/// <see cref="ShapeBoxKind.Measured"/> to within a stated tolerance (decision 2798), only an
/// <see cref="ShapeBoxKind.Enclosure"/>, or <see cref="ShapeBoxKind.Unknown"/>, with the reason where it isn't known. An
/// unknown box is never a figure: its size is asked of <see cref="Box"/>, which throws where it is neither known nor measured.
/// </summary>
/// <remarks>
/// <para>
/// Kerf gives a face it can't bound tightly a coarser box that still holds it (decision 2977): its loose box, or the whole
/// space (±1e100) where nothing finite is proved, as for a damaged face with an edge it can't read (decision 2748) or a
/// spline continued through a zero of its weight. Read as a size, the whole space would make a through hole 3.5e100 long
/// or a mesh 3.5e97 coarse, and a box larger than the shape by an unknown amount is no size either. So the box is given
/// with what is known of it, and <see cref="Reason"/> says why it isn't known, with the kernel's code
/// <c>measurement.box-fallback</c>.
/// </para>
/// <para>
/// The kernel's and Kerf.Modeling's <c>CheckedBounds</c> give one, worked out once for a shape's
/// geometry at its placement and kept with it, as the geometry never changes. Reading it raises nothing into any ambient
/// scope: the reason is in the value, for every reader alike.
/// </para>
/// <para>
/// Where the box asked falls back, Kerf measures it from a fine mesh of the faces that fell back, grown by the deflection the
/// mesh is kept to (decision 2798): <see cref="ShapeBoxKind.Measured"/>, a size, which <see cref="Box"/> gives, but known only
/// to within <see cref="Tolerance"/>, which a caller tells from a known box by <see cref="Kind"/> (or <see cref="IsKnown"/>,
/// or a <see cref="Tolerance"/> above zero), and which <see cref="Reason"/> says, with the code
/// <c>measurement.box-measured</c>. Where the mesh fails, or can't keep to its deflection, the box stays an enclosure or
/// unknown.
/// </para>
/// <para><c>default(ShapeBox)</c> is a known empty box. Equality is exact: the kind, the box, the tolerance and the reason
/// (by the diagnostic's own equality).</para>
/// </remarks>
public readonly struct ShapeBox : IEquatable<ShapeBox>
{
    private readonly BoundingBox _box;

    // The tolerance of a measured box; 0 otherwise (Tolerance gives an enclosure's or unknown box's as infinite)
    private readonly double _tolerance;

    private ShapeBox(ShapeBoxKind kind, BoundingBox box, Diagnostic? reason, double tolerance = 0.0)
    {
        Kind = kind;
        _box = box;
        Reason = reason;
        _tolerance = tolerance;
    }

    /// <summary>A known box: <paramref name="box"/>, finite or empty.</summary>
    /// <exception cref="ArgumentException"><paramref name="box"/> isn't finite.</exception>
    internal static ShapeBox Known(BoundingBox box) =>
        IsFinite(box) ? new(ShapeBoxKind.Known, box, null) : throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A known box is finite.", nameof(box)));

    /// <summary>A finite box that holds the shape but may be larger than it, and why.</summary>
    /// <exception cref="ArgumentException"><paramref name="box"/> is empty or isn't finite, or <paramref name="reason"/> isn't a
    /// warning.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="reason"/> is null.</exception>
    internal static ShapeBox Of(BoundingBox box, Diagnostic reason)
    {
        if (box.IsEmpty || !IsFinite(box))
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("An enclosure is a finite box that isn't empty.", nameof(box)));
        }

        return new(ShapeBoxKind.Enclosure, box, Checked(reason));
    }

    /// <summary>A box measured from a mesh: <paramref name="box"/>, holding the shape and no side of it more than
    /// <paramref name="tolerance"/> past the shape's, and the note saying so.</summary>
    /// <exception cref="ArgumentException"><paramref name="box"/> is empty or isn't finite, <paramref name="tolerance"/> isn't a
    /// finite number more than zero, or <paramref name="note"/> isn't a warning.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="note"/> is null.</exception>
    internal static ShapeBox Measured(BoundingBox box, double tolerance, Diagnostic note)
    {
        if (box.IsEmpty || !IsFinite(box))
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A measured box is a finite box that isn't empty.", nameof(box)));
        }

        if (!(tolerance > 0 && double.IsFinite(tolerance)))
        {
            throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("A measured box's tolerance is a finite number more than zero.", nameof(tolerance)));
        }

        return new(ShapeBoxKind.Measured, box, Checked(note), tolerance);
    }

    /// <summary>A box that isn't known, and why.</summary>
    /// <exception cref="ArgumentException"><paramref name="reason"/> isn't a warning.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="reason"/> is null.</exception>
    internal static ShapeBox Unknown(Diagnostic reason) => new(ShapeBoxKind.Unknown, default, Checked(reason));

    /// <summary>What is known of the box.</summary>
    public ShapeBoxKind Kind { get; }

    /// <summary>Whether the box is known (<see cref="ShapeBoxKind.Known"/>); false for a measured box, a size only to within
    /// its <see cref="Tolerance"/>.</summary>
    public bool IsKnown => Kind == ShapeBoxKind.Known;

    /// <summary>
    /// How far, at most, each side of <see cref="Box"/> may lie past the shape's own: 0 where the box is known; the measured
    /// box's tolerance where it is <see cref="ShapeBoxKind.Measured"/> (the deflection its mesh is kept to, decision 2798);
    /// positive infinity for an enclosure or an unknown box, larger than the shape by an amount nobody knows. No side lies
    /// short of the shape's. It is said of the tight box; a loose box adds what its known counterpart adds (the shape's
    /// tolerances, and its edges' loose boxes, which may lie past their curves), so a measured loose box may lie further past
    /// the shape on the large side, never short of it.
    /// </summary>
    public double Tolerance => Kind switch
    {
        ShapeBoxKind.Known => 0.0,
        ShapeBoxKind.Measured => _tolerance,
        _ => double.PositiveInfinity,
    };

    // Known or measured: a size
    private bool HasSize => Kind is ShapeBoxKind.Known or ShapeBoxKind.Measured;

    /// <summary>
    /// Why the box isn't known, a warning with the code <c>measurement.box-fallback</c>; null where it is. Where Kerf held a
    /// face by a coarser enclosure it is the kernel's own warning, whose value <c>faces</c> counts them; where the box isn't
    /// finite though no face fell back (the shape's geometry reaches infinity: a face on a whole plane, a line), it says
    /// so, and <c>faces</c> is 0. Where the box was measured, the note saying so, with the code
    /// <c>measurement.box-measured</c>: the faces measured (its value <c>faces</c>), the tolerance (<c>tolerance</c>),
    /// whether the mesh's distance from the surface is proven (<c>proven</c>, 1 or 0) and the fallback's reason.
    /// </summary>
    public Diagnostic? Reason { get; }

    /// <summary>
    /// The box, where it is known (empty for a shape with nothing to bound) or measured: a size, to within
    /// <see cref="Tolerance"/>.
    /// </summary>
    /// <exception cref="InvalidOperationException">The box is neither known nor measured (ask <see cref="Kind"/> or
    /// <see cref="TryGetBox"/> first): its message is the diagnostic <c>measurement.box-unknown</c>, saying why.</exception>
    public BoundingBox Box => HasSize ? _box : throw NotKnown("its size isn't known");

    /// <summary>
    /// A finite box that holds the shape: the box where it is known or measured, else the enclosure. For a reader that needs
    /// only that (how far is far enough), never a size or a place, which are <see cref="Box"/>.
    /// </summary>
    /// <exception cref="InvalidOperationException">No finite box is known to hold the shape (<see cref="ShapeBoxKind.Unknown"/>);
    /// its diagnostic is <c>measurement.box-unknown</c>, saying why.</exception>
    public BoundingBox Enclosure => Kind != ShapeBoxKind.Unknown ? _box : throw NotKnown("no finite box is known to hold it");

    /// <summary>The box, where it is known or measured (<see cref="Box"/>).</summary>
    public bool TryGetBox(out BoundingBox box)
    {
        box = HasSize ? _box : default;
        return HasSize;
    }

    /// <summary>A finite box that holds the shape (<see cref="Enclosure"/>), where one is known.</summary>
    public bool TryGetEnclosure(out BoundingBox box)
    {
        bool has = Kind != ShapeBoxKind.Unknown;
        box = has ? _box : default;
        return has;
    }

    /// <summary>The code of the failure a box that isn't known gives where its size is asked: <c>measurement.box-unknown</c>,
    /// public as the kernel's <c>MeasurementDiagnostics.BoxUnknown</c>, beside the other measurement codes.</summary>
    internal static DiagnosticCode UnknownCode { get; } = new("measurement.box-unknown");

    /// <summary>The code of a measured box's note: <c>measurement.box-measured</c>, public as the kernel's
    /// <c>MeasurementDiagnostics.BoxMeasured</c>.</summary>
    internal static DiagnosticCode MeasuredCode { get; } = new("measurement.box-measured");

    /// <inheritdoc/>
    public bool Equals(ShapeBox other) =>
        Kind == other.Kind && _box == other._box && _tolerance.Equals(other._tolerance) && Equals(Reason, other.Reason);

    /// <inheritdoc/>
    public override bool Equals(object? obj) => obj is ShapeBox other && Equals(other);

    /// <inheritdoc/>
    public override int GetHashCode() => HashCode.Combine(Kind, _box, _tolerance, Reason);

    /// <summary>Exact equality.</summary>
    public static bool operator ==(ShapeBox left, ShapeBox right) => left.Equals(right);

    /// <summary>Exact inequality.</summary>
    public static bool operator !=(ShapeBox left, ShapeBox right) => !left.Equals(right);

    /// <inheritdoc/>
    public override string ToString() => Kind switch
    {
        ShapeBoxKind.Known => $"ShapeBox(known: {_box})",
        ShapeBoxKind.Measured => string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"ShapeBox(measured to within {_tolerance:G6}: {_box}; {Reason!.Message})"),
        ShapeBoxKind.Enclosure => $"ShapeBox(enclosure only: {_box}; {Reason!.Message})",
        _ => $"ShapeBox(unknown; {Reason!.Message})",
    };

    // Every side finite: an open side reads ±1e100, past half of Tolerances.Infinite
    internal static bool IsFinite(in BoundingBox box) =>
        box.IsEmpty || !box.IsInfinite && double.IsFinite(box.Minimum.X) && double.IsFinite(box.Minimum.Y) && double.IsFinite(box.Minimum.Z)
                       && double.IsFinite(box.Maximum.X) && double.IsFinite(box.Maximum.Y) && double.IsFinite(box.Maximum.Z);

    private static Diagnostic Checked(Diagnostic reason)
    {
        Kerf.Engine.Foundation.KernelFaults.ThrowIfNull(reason);
        return reason.IsError ? throw Kerf.Engine.Foundation.KernelFaults.Marked(new KernelArgumentException("The reason is a warning.", nameof(reason))) : reason;
    }

    private BoxUnknownException NotKnown(string what) =>
        new(Diagnostic.Error(UnknownCode, $"The shape's box isn't known, so {what}: {Reason!.Message}"));
}
