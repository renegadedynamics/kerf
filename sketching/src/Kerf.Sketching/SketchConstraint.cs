using System.Collections.Immutable;

namespace Kerf.Sketching;

/// <summary>What a <see cref="SketchConstraint"/> requires (sketching/docs/equations.md gives each one's equations).</summary>
public enum SketchConstraintKind
{
    /// <summary>Two points at the same place.</summary>
    Coincident,

    /// <summary>A point on a line's infinite line (or, with <see cref="SketchConstraint.WithinEnds"/>, between its ends), or on a circle, an arc's circle, an ellipse or an elliptical arc's ellipse (or between the arc's ends).</summary>
    On,

    /// <summary>A line or an ellipse's major axis horizontal (along the plane's x axis), or two points at the same y.</summary>
    Horizontal,

    /// <summary>A line or an ellipse's major axis vertical (along the plane's y axis), or two points at the same x.</summary>
    Vertical,

    /// <summary>Two lines parallel, either way round.</summary>
    Parallel,

    /// <summary>Two lines perpendicular.</summary>
    Perpendicular,

    /// <summary>Two lines on one infinite line.</summary>
    Collinear,

    /// <summary>A line and a curve, or two curves, tangent (circles, arcs, ellipses and elliptical arcs; an ellipse and a curve at a point they share); or a line and an arc, or two arcs, tangent at their given end points (arcs or elliptical arcs), or a spline's end and a line's, an arc's or another spline's.</summary>
    Tangent,

    /// <summary>Two lines of equal length, or two circles or arcs of equal radius.</summary>
    Equal,

    /// <summary>Two circles, arcs, ellipses or elliptical arcs with the same centre.</summary>
    Concentric,

    /// <summary>A point at the middle of a line, an arc or an elliptical arc.</summary>
    Midpoint,

    /// <summary>Two points symmetric about a line or a point.</summary>
    Symmetric,

    /// <summary>A point or an entity fixed where it was when the constraint was added (or where it was given).</summary>
    Fix,

    /// <summary>A dimension: the distance between two points, a point and a line, or two parallel lines.</summary>
    Distance,

    /// <summary>A dimension: the distance along the plane's x axis between two points.</summary>
    HorizontalDistance,

    /// <summary>A dimension: the distance along the plane's y axis between two points.</summary>
    VerticalDistance,

    /// <summary>A dimension: a line's length.</summary>
    Length,

    /// <summary>A dimension: a circle's or arc's radius.</summary>
    Radius,

    /// <summary>A dimension: a circle's or arc's diameter.</summary>
    Diameter,

    /// <summary>A dimension: the angle from one line's direction to another's, counter-clockwise, in degrees.</summary>
    Angle,

    /// <summary>A dimension: an arc's sweep, counter-clockwise from its start to its end, in degrees.</summary>
    SweepAngle,

    /// <summary>A dimension: an ellipse's or elliptical arc's major radius, from its centre to its major axis's end.</summary>
    MajorRadius,

    /// <summary>A dimension: an ellipse's or elliptical arc's minor radius.</summary>
    MinorRadius,

    /// <summary>
    /// An entity held as a copy of another moved by a whole number of steps: every point of the copy is the same point of
    /// the original moved by <see cref="SketchConstraint.Multiplier"/> times a line's vector, from its start to its end
    /// (<see cref="ConstrainedSketch.Translated"/>).
    /// </summary>
    Translated,

    /// <summary>
    /// An entity held as a copy of another turned about a point by a whole number of times a fixed angle
    /// (<see cref="SketchConstraint.Value"/>, degrees; <see cref="ConstrainedSketch.Rotated"/>).
    /// </summary>
    Rotated,

    /// <summary>
    /// A line, circle or arc held as the offset of another by a fixed distance (<see cref="SketchConstraint.Value"/>, mm),
    /// to the left as the original runs (<see cref="ConstrainedSketch.Offset"/>).
    /// </summary>
    Offset,
}

/// <summary>
/// Where an offset copy's ends are (<see cref="ConstrainedSketch.Offset"/>): each the original's end moved along its
/// normal there, or only on the offset curve, to meet a neighbour's copy.
/// </summary>
public enum SketchOffsetEnds
{
    /// <summary>Both ends moved along the original's normal at its ends: the copy adds no freedom, and copies of curves meeting smoothly meet.</summary>
    Moved,

    /// <summary>The start only on the offset curve, free along it (one freedom, for a <see cref="ConstrainedSketch.Coincident"/> with a neighbour's copy); the end moved.</summary>
    StartMeets,

    /// <summary>The end only on the offset curve, free along it; the start moved.</summary>
    EndMeets,

    /// <summary>Both ends only on the offset curve, each free along it.</summary>
    BothMeet,
}

/// <summary>
/// A constraint of a <see cref="ConstrainedSketch"/>, with an id the caller chose, made by the sketch's methods
/// (<see cref="ConstrainedSketch.Coincident"/> and the rest). A dimension (<see cref="IsDimension"/>) is driving, when it
/// sets its <see cref="Distance"/> or <see cref="Angle"/>, or driven, when it only measures it after the solve (<see cref="SketchSolution.DrivenValues"/>).
/// </summary>
public sealed record SketchConstraint
{
    internal SketchConstraint(string id, SketchConstraintKind kind, ImmutableArray<string> references, double? value = null,
                              bool isDriven = false, bool withinEnds = false, SketchEntity? anchor = null, int multiplier = 0,
                              SketchOffsetEnds ends = SketchOffsetEnds.Moved)
    {
        Id = id;
        Kind = kind;
        References = references;
        Value = value;
        IsDriven = isDriven;
        WithinEnds = withinEnds;
        Anchor = anchor;
        Multiplier = multiplier;
        Ends = ends;
    }

    /// <summary>The id the caller gave it: unique in its sketch among entities and constraints, with no '.'.</summary>
    public string Id { get; }

    /// <summary>What it requires.</summary>
    public SketchConstraintKind Kind { get; }

    /// <summary>The entities and points it concerns, by id (<c>"bottom"</c>, <c>"bottom.start"</c>), in the order given.</summary>
    public ImmutableArray<string> References { get; }

    /// <summary>
    /// A driving dimension's value as the solver takes it: millimetres, or degrees for an angle's (<see cref="IsAngular"/>);
    /// a <see cref="SketchConstraintKind.Rotated"/>'s angle or an <see cref="SketchConstraintKind.Offset"/>'s distance;
    /// null otherwise. Public as <see cref="Distance"/> or <see cref="Angle"/> (unit ANG).
    /// </summary>
    internal double? Value { get; }

    /// <summary>
    /// A driving dimension's distance, length, radius or diameter, or an <see cref="SketchConstraintKind.Offset"/>'s
    /// distance (a fixed value the solve never moves), in millimetres; null for an angle's and otherwise.
    /// </summary>
    public double? Distance => IsAngular ? null : Value;

    /// <summary>
    /// A driving <see cref="SketchConstraintKind.Angle"/> or <see cref="SketchConstraintKind.SweepAngle"/>'s value, or a
    /// <see cref="SketchConstraintKind.Rotated"/>'s angle (a fixed value the solve never moves), held in degrees as the
    /// solver takes it; null otherwise.
    /// </summary>
    public Kerf.Geometry.Angle? Angle => IsAngular && Value is { } degrees ? Kerf.Geometry.Angle.FromDegrees(degrees) : null;

    /// <summary>Whether its value is an angle: an <see cref="SketchConstraintKind.Angle"/>, a <see cref="SketchConstraintKind.SweepAngle"/> or a <see cref="SketchConstraintKind.Rotated"/>.</summary>
    public bool IsAngular => Kind is SketchConstraintKind.Angle or SketchConstraintKind.SweepAngle or SketchConstraintKind.Rotated;

    /// <summary>Whether it is a dimension driven by the geometry: it measures and doesn't constrain.</summary>
    public bool IsDriven { get; }

    /// <summary>Whether it is a dimension.</summary>
    public bool IsDimension => Kind is >= SketchConstraintKind.Distance and <= SketchConstraintKind.MinorRadius;

    /// <summary>Whether it holds an entity as a copy of another (<see cref="SketchConstraintKind.Translated"/>, <see cref="SketchConstraintKind.Rotated"/>, <see cref="SketchConstraintKind.Offset"/>): its first reference the copy, its second the original.</summary>
    public bool IsCopy => Kind is SketchConstraintKind.Translated or SketchConstraintKind.Rotated or SketchConstraintKind.Offset;

    /// <summary>For <see cref="SketchConstraintKind.Translated"/> and <see cref="SketchConstraintKind.Rotated"/>: how many steps or turns the copy is from its original, a whole number, never 0, negative the other way; 0 otherwise.</summary>
    public int Multiplier { get; }

    /// <summary>For <see cref="SketchConstraintKind.Offset"/>: where the copy's ends are; <see cref="SketchOffsetEnds.Moved"/> otherwise.</summary>
    public SketchOffsetEnds Ends { get; }

    /// <summary>For <see cref="SketchConstraintKind.On"/>: whether the point must also lie between the line's or arc's ends.</summary>
    public bool WithinEnds { get; }

    /// <summary>
    /// For <see cref="SketchConstraintKind.Fix"/>: the entity or point (a <see cref="SketchPoint"/> named by the reference)
    /// as it is fixed; null otherwise.
    /// </summary>
    public SketchEntity? Anchor { get; }

    /// <inheritdoc/>
    public bool Equals(SketchConstraint? other) =>
        other is not null && Id == other.Id && Kind == other.Kind && References.SequenceEqual(other.References)
        && Nullable.Equals(Value, other.Value) && IsDriven == other.IsDriven && WithinEnds == other.WithinEnds && Equals(Anchor, other.Anchor)
        && Multiplier == other.Multiplier && Ends == other.Ends;

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Id, StringComparer.Ordinal);
        hash.Add(Kind);
        foreach (string reference in References)
            hash.Add(reference, StringComparer.Ordinal);
        hash.Add(Value);
        hash.Add(IsDriven);
        hash.Add(WithinEnds);
        hash.Add(Anchor);
        hash.Add(Multiplier);
        hash.Add(Ends);
        return hash.ToHashCode();
    }

    internal SketchConstraint WithValue(double? value, bool isDriven) => new(Id, Kind, References, value, isDriven, WithinEnds, Anchor, Multiplier, Ends);
}
