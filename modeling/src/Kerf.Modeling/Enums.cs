// Ported from build123d/build_enums.py
using Kerf.Exchange;

namespace Kerf.Modeling;

/// <summary>Align an object about an axis.</summary>
public enum Align
{
    /// <summary>Align the minimum extent with the axis.</summary>
    Minimum,
    /// <summary>Centre the object on the axis.</summary>
    Center,
    /// <summary>Align the maximum extent with the axis.</summary>
    Maximum,
    /// <summary>Leave the object where it is.</summary>
    None,
}

/// <summary>DXF export spline approximation strategy.</summary>
public enum ApproximationKind
{
    /// <summary>Approximate splines with arcs.</summary>
    Arc,
    /// <summary>Don't approximate.</summary>
    None,
    /// <summary>Approximate with simpler splines.</summary>
    Spline,
}

/// <summary>Angular rotation direction.</summary>
public enum AngularDirection
{
    /// <summary>Clockwise.</summary>
    Clockwise,
    /// <summary>Counter-clockwise.</summary>
    Counterclockwise,
}

/// <summary>
/// Where a sheet-metal bend sits relative to its bend line: which feature of the formed bend lands on
/// the line. The bend reaches from there into the moving side.
/// </summary>
public enum BendPosition
{
    /// <summary>The bend straddles the line.</summary>
    Center,
    /// <summary>The inside mould line falls on the line.</summary>
    MaterialInside,
    /// <summary>The outside mould line falls on the line.</summary>
    MaterialOutside,
    /// <summary>The whole bend lies past the line.</summary>
    BendOutside,
}

/// <summary>Which centre of an object to use.</summary>
public enum CenterOf
{
    /// <summary>The geometric centre.</summary>
    Geometry,
    /// <summary>The centre of mass.</summary>
    Mass,
    /// <summary>The centre of the bounding box.</summary>
    BoundingBox,
}

/// <summary>
/// Continuity level for geometric connections, such as shared vertices between edges or shared edges
/// between faces. Compatible with OCCT's GeomAbs_Shape.
/// </summary>
public enum ContinuityLevel
{
    /// <summary>Positional continuity: elements meet but may have sharp angles.</summary>
    C0 = 0,
    /// <summary>Tangent continuity: elements share a tangent direction at the junction.</summary>
    C1 = 1,
    /// <summary>Curvature continuity: elements share curvature at the junction.</summary>
    C2 = 2,
}

/// <summary>
/// How the material of a shape sits around one of its elements. It is a property of the element's
/// relationship to the shape it was selected from, not of the element alone.
/// </summary>
public enum Convexity
{
    /// <summary>The material closes around the element by less than half a turn (the outer edge of a box).</summary>
    Convex,
    /// <summary>By more than half a turn (the inner corner of a pocket, a hole).</summary>
    Concave,
    /// <summary>The boundary passes through without bending (a fillet seam, a planar face).</summary>
    Smooth,
    /// <summary>Both senses are present (a face with principal curvatures of opposite sign).</summary>
    Saddle,
}

/// <summary>Order to apply extrinsic rotations, about the fixed world axes.</summary>
public enum Extrinsic
{
#pragma warning disable CS1591 // Self-describing axis orders
    XYZ, XZY, YZX, YXZ, ZXY, ZYX, XYX, XZX, YZY, YXY, ZXZ, ZYZ,
#pragma warning restore CS1591
}

/// <summary>Order to apply intrinsic rotations, about the rotating object's own axes.</summary>
public enum Intrinsic
{
#pragma warning disable CS1591 // Self-describing axis orders
    XYZ, XZY, YZX, YXZ, ZXY, ZYX, XYX, XZX, YZY, YXY, ZXZ, ZYZ,
#pragma warning restore CS1591
}

/// <summary>Moving frame calculation method.</summary>
public enum FrameMethod
{
    /// <summary>The Frenet frame.</summary>
    Frenet,
    /// <summary>The corrected Frenet frame, which avoids flips.</summary>
    CorrectedFrenet,
}

/// <summary>CAD geometry object type.</summary>
public enum GeometryKind
{
#pragma warning disable CS1591 // Self-describing geometry kinds
    Plane, Cylinder, Cone, Sphere, Torus, Bezier, BSpline, Revolution, Extrusion, Offset,
    Line, Circle, Ellipse, Hyperbola, Parabola, Other,
#pragma warning restore CS1591
}

/// <summary>Arrow head types.</summary>
public enum HeadKind
{
#pragma warning disable CS1591
    Straight, Curved, Filleted,
#pragma warning restore CS1591
}

/// <summary>Sheet metal hem styles.</summary>
public enum HemKind
{
    /// <summary>180° fold flat onto the sheet.</summary>
    Flat,
    /// <summary>180° fold with a gap.</summary>
    Open,
    /// <summary>Teardrop profile fold.</summary>
    Teardrop,
    /// <summary>Open rolled curl, with no flat leg.</summary>
    Rolled,
}

/// <summary>Reference surface represented by a sheet-metal shell.</summary>
public enum SheetSurface
{
#pragma warning disable CS1591
    Inside, Outside, Middle, Neutral,
#pragma warning restore CS1591
}

/// <summary>Which side of a split to keep; for a tangent arc, which of its two solutions.</summary>
public enum Keep
{
#pragma warning disable CS1591
    All, Bottom, Both, Inside, Outside, Top,
#pragma warning restore CS1591
}

/// <summary>
/// An offset's corners: rounded or mitred. build123d's <c>Kind.TANGENT</c> has no counterpart: in 2D it gave the mitre's
/// result or nothing, and 3D offsets take only these two (kernel decision 1982).
/// </summary>
public enum Kind
{
#pragma warning disable CS1591
    Arc, Intersection,
#pragma warning restore CS1591
}


/// <summary>Which of the two arcs through the same end points to take.</summary>
public enum Sagitta
{
    /// <summary>The short arc.</summary>
    Short = 0,
    /// <summary>The long arc.</summary>
    Long = -1,
    /// <summary>Both arcs.</summary>
    Both = 1,
}

/// <summary>Where a sheet-metal flange length is measured from.</summary>
public enum LengthFrom
{
    /// <summary>From the bend tangent line: the flat wall alone.</summary>
    Tangent,
    /// <summary>From the inner virtual sharp.</summary>
    InnerSharp,
    /// <summary>From the outer virtual sharp.</summary>
    OuterSharp,
}

/// <summary>Which side of a right triangle a length is.</summary>
public enum LengthMode
{
    /// <summary>The hypotenuse: the line itself.</summary>
    Diagonal,
    /// <summary>The run along the reference axis.</summary>
    Horizontal,
    /// <summary>The height off the reference axis.</summary>
    Vertical,
}

/// <summary>3MF mesh types, typically for 3D printing.</summary>
public enum MeshKind
{
#pragma warning disable CS1591
    Other, Model, Support, SolidSupport,
#pragma warning restore CS1591
}

/// <summary>Methods for displaying numbers.</summary>
public enum NumberDisplay
{
#pragma warning disable CS1591
    Decimal, Fraction,
#pragma warning restore CS1591
}

/// <summary>Position along a curve mode.</summary>
public enum PositionMode
{
    /// <summary>A distance along the curve, from 0 to its length.</summary>
    Length,
    /// <summary>A fraction of the curve's length, from 0 to 1.</summary>
    Parameter,
}

/// <summary>Precision of the geometric data written to a STEP file.</summary>
public enum PrecisionMode
{
#pragma warning disable CS1591 // Values match OCCT's write.precision.mode
    Session = 2, Greatest = 1, Average = 0, Least = -1,
#pragma warning restore CS1591
}

/// <summary>Sheet metal relief shapes. Each names a shape, not a placement.</summary>
public enum ReliefKind
{
    /// <summary>A circular cut.</summary>
    Round,
    /// <summary>Square-cornered, aligned to the fold lines.</summary>
    Square,
    /// <summary>A slot with rounded ends.</summary>
    Obround,
    /// <summary>Continues the flange gap through a corner.</summary>
    ConstantWidth,
}

/// <summary>Which sub-shapes of an object to pick by the record of the operation that made it.</summary>
/// <remarks>
/// <see cref="Last"/> and <see cref="New"/> read the record of the operation that made the object
/// (<see cref="ModelShape.History"/>): <c>part.Faces(Select.Last)</c>. Asked of an object with none, they fail with
/// <see cref="ModelingDiagnostics.NoHistory"/>: what the operation made is then unknown, not none. All of them is
/// <c>part.Faces()</c>. What an earlier step made, through the steps since, is <see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/>.
/// There is no zero member: <c>default(Select)</c> is refused with <see cref="ArgumentOutOfRangeException"/>.
/// </remarks>
public enum Select
{
    /// <summary>The features the last operation brought in or created.</summary>
    Last = 1,
    /// <summary>Only the features that existed in no input of the last operation.</summary>
    New = 2,
}

/// <summary>
/// What "made by" adds to the sub-shapes wholly made by the step asked about
/// (<see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/>); flags, to combine.
/// </summary>
[Flags]
public enum MadeByIncluding
{
    /// <summary>Only what is wholly the step's own.</summary>
    Own = 0,
    /// <summary>
    /// Also what is partly the step's and partly another's: a face merged from the faces of two steps, as where a boss is
    /// flush with a plate's side, or a sub-shape partly from a shape with no record taken in after the step.
    /// </summary>
    Shared = 1,
    /// <summary>Also what a later step generated from what the step made: a fillet's faces, from the edges it rounded.</summary>
    Generated = 2,
    /// <summary>
    /// Also the copies a mirror or a pattern made of what the step made. This is how copies are found by who made them:
    /// a copy is what it copies placed again, never derived from it, so "derived from" doesn't find a copy's own faces.
    /// </summary>
    Copies = 4,
}

/// <summary>2D offset types.</summary>
public enum Side
{
#pragma warning disable CS1591
    Left, Right, Both,
#pragma warning restore CS1591
}

/// <summary>A measure of a shape to sort, group or filter by: <c>edges.OrderBy(ShapeKey.Length)</c>.</summary>
public enum ShapeKey
{
#pragma warning disable CS1591
    Length, Radius, Area, Volume, Distance,
#pragma warning restore CS1591
}

/// <summary>
/// What a chamfer does at a convex arc of its face whose radius is no more than the chamfer's length on that face (a Kerf
/// addition, not build123d's; the kernel's docs/chamfer-corners.md).
/// </summary>
public enum TightCorners
{
    /// <summary>Refuse, saying what fits.</summary>
    Refuse,

    /// <summary>Let the corner collapse to a point: the straight insets beside it meet, and the chamfer over the arc is a cone
    /// from there to the arc's contact on the other face. Whole loops of a planar face, their sides square to it.</summary>
    Collapse,
}

/// <summary>
/// How a tapered extrusion makes the corners of its profile's outline as the taper moves it (a Kerf addition, decision
/// 2936 and the rounded corners' decision).
/// </summary>
public enum TaperCorners
{
    /// <summary>Sharp, the default: the sides moved by the taper meet, each carried on past its end where the corner opens
    /// (a line along itself, an arc round its circle, a free-form curve round its end's circle of curvature: rule C). Where
    /// two sides carried on curve away and stop meeting, the taper fails with
    /// <see cref="ModelingDiagnostics.TaperCornerGap"/>.</summary>
    Sharp,

    /// <summary>Rounded: the true offset of the outline. A corner the taper opens out (a convex corner widening, or a concave
    /// one narrowing) is rounded about the profile's vertex at the distance moved, a cone from the vertex tangent to both
    /// sides, so no side is carried on past its end there; a corner the taper closes (a convex corner narrowing, or a
    /// concave one widening) stays sharp, where the sides simply meet.</summary>
    Rounded,
}

/// <summary>Sweep discontinuity handling option.</summary>
public enum Transition
{
#pragma warning disable CS1591
    RightCorner, RoundCorner, Transformed,
#pragma warning restore CS1591
}

/// <summary>Standard units. <see cref="UnitExtensions.Symbol"/> gives the unit's symbol.</summary>
public enum Unit
{
    /// <summary>Micrometre (µm).</summary>
    Micrometer,
    /// <summary>Millimetre (mm).</summary>
    Millimeter,
    /// <summary>Centimetre (cm).</summary>
    Centimeter,
    /// <summary>Metre (m).</summary>
    Meter,
    /// <summary>Inch (in).</summary>
    Inch,
    /// <summary>Foot (ft).</summary>
    Foot,
    /// <summary>Gram (g).</summary>
    Gram,
    /// <summary>Kilogram (kg).</summary>
    Kilogram,
    /// <summary>Pound (lb).</summary>
    Pound,
}

/// <summary>Helpers for <see cref="LengthUnit"/>.</summary>
public static class UnitExtensions
{
    /// <summary>The unit's symbol, e.g. "mm".</summary>
    public static string Symbol(this LengthUnit unit) => unit switch
    {
        LengthUnit.Micrometer => "µm",
        LengthUnit.Millimeter => "mm",
        LengthUnit.Centimeter => "cm",
        LengthUnit.Meter => "m",
        LengthUnit.Inch => "in",
        LengthUnit.Foot => "ft",
        LengthUnit.Gram => "g",
        LengthUnit.Kilogram => "kg",
        LengthUnit.Pound => "lb",
        _ => throw new ArgumentOutOfRangeException(nameof(unit)),
    };
}

/// <summary>Which face of the target an extrusion runs up to.</summary>
public enum Until
{
#pragma warning disable CS1591
    Next, Last, Previous, First,
#pragma warning restore CS1591
}
