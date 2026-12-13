// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Measurement;

/// <summary>
/// How an edge's meetings with a face are found (<c>MeasureOperations.FindMeetings(Edge, Face, MeetingOptions)</c>,
/// decision 89601).
/// </summary>
public sealed record MeetingOptions
{
    /// <summary>
    /// The distance T within which the edge meets the face: every place of the edge within T of the face is reported, and
    /// nothing further than 1.1 T from it (but see <see cref="CountEdgeTolerances"/>). Null (the default) is the caller's
    /// own: the kernel's linear tolerance, 1e-7, for <c>edge.FindMeetings</c>; Kerf.Modeling's 1e-6 for its
    /// <c>ReferencePoints.Intersections</c>.
    /// </summary>
    public double? Tolerance { get; init; }

    /// <summary>The arc length along the edge past which a meeting is a <see cref="MeetingKind.Stretch"/>; null (the
    /// default) is 1000 × <see cref="Tolerance"/>.</summary>
    public double? StretchLength { get; init; }

    /// <summary>
    /// The most work the intersection may do (reading the face's edges and vertices, subdivision steps, the point
    /// classifier's making, once a call, and its calls, each counting what it looked at, a wire's polygon by its points;
    /// the exact distance's, counting in proportion to the face's edges; and the meetings' own searches, counted over
    /// everything); null (the default) is 20,000 plus 200 for every piece of the edge's curve and every edge and vertex of
    /// the face (on a freeform face 200,000 plus 200 more for every patch of its surface), at most 2,000,000 (a few
    /// seconds). A limit of 2,000,000 set on a freeform face can take about 20 s (a curve beside a bicubic face far from
    /// the origin), so a UI thread should keep the default. Reaching it fails with
    /// <see cref="MeasurementDiagnostics.IntersectionUnsettled"/>, never a partial answer, and raising it may let the call
    /// answer. A run of the edge inside a face of many holes costs a few dozen units however many holes: with the default,
    /// a 4,000-span wobble (2,001 runs) over a plate of 40,000 holes answers in about a second. Inside a face bounded by one
    /// wire of many edges a run costs about a quarter of its edges, so with the default such a call over a wire of 50,000
    /// edges fails within a second or two.
    /// </summary>
    public int? WorkLimit { get; init; }

    /// <summary>
    /// Whether the face reaches as far as its edges' and vertices' own tolerances where those exceed
    /// <see cref="Tolerance"/>, as the point classifier and the solid classifier take it (true, the default): a meeting there
    /// is flagged <see cref="MeetingFlags.OnBoundary"/> and may lie further than 1.1 T from the face's surface; its
    /// <see cref="MeetingEnd.Distance"/> says how far. False keeps strictly to <see cref="Tolerance"/>; a place of the edge
    /// near the face's surface within such a tolerance of its edge then fails as undecided, as the point classifier can't
    /// answer strictly there.
    /// </summary>
    public bool CountEdgeTolerances { get; init; } = true;
}

/// <summary>What kind of meeting an edge has with a face.</summary>
public enum MeetingKind
{
    /// <summary>The edge passes from one side of the face to the other.</summary>
    Crossing,

    /// <summary>The edge comes within the tolerance of the face and leaves on the side it came from, over a run no longer
    /// than the stretch length; or two crossings too close to tell apart (see <see cref="MeetingFlags.MayBeTwoCrossings"/>).</summary>
    Touch,

    /// <summary>The edge lies within the tolerance of the face over a run longer than the stretch length.</summary>
    Stretch,
}

/// <summary>Which side of the face, by the face's outward normal (its orientation applied).</summary>
public enum FaceSide
{
    /// <summary>The side the face's normal points to.</summary>
    Front,

    /// <summary>The other side.</summary>
    Back,

    /// <summary>A stretch whose two ends lie on different sides.</summary>
    Mixed,

    /// <summary>Not known: an end on the face within rounding, or where the face ends.</summary>
    Unknown,
}

/// <summary>What else is known of a meeting.</summary>
[Flags]
public enum MeetingFlags
{
    /// <summary>Nothing further.</summary>
    None = 0,

    /// <summary>No point of it was found within the tolerance: it lies between T and 1.1 T of the face (or, flagged
    /// <see cref="OnBoundary"/>, within an edge's or vertex's own larger tolerance of it). Never on a
    /// <see cref="MeetingKind.Crossing"/> away from the face's bounding edges and vertices, which meets the face. A
    /// crossing within a bounding edge's or vertex's tube may carry it with that one's distance even where it truly meets
    /// the face (by a pole bounded by edges, say), so a caller that drops meetings flagged so may drop real crossings
    /// there.</summary>
    NearTolerance = 1,

    /// <summary>Part of it lies within reach of one of the face's edges or vertices that bound it (a seam, with the face on
    /// both sides, doesn't).</summary>
    OnBoundary = 2,

    /// <summary>It runs to an end of the edge.</summary>
    AtEdgeEnd = 4,

    /// <summary>It may be two crossings too close together to separate within the depth limit (the result's warning
    /// <see cref="MeasurementDiagnostics.IntersectionMayBeTwo"/> says so too).</summary>
    MayBeTwoCrossings = 8,
}

/// <summary>A place on the edge: its curve's parameter, the point, and its distance from the face.</summary>
/// <param name="Parameter">The parameter of the edge's 3D curve.</param>
/// <param name="Point">The point of the curve there.</param>
/// <param name="Distance">The distance from the face: from its surface where the point's nearest place on it is in the face
/// (inside a run the face's classifier put in it, or, near the face's edges, where the classifier puts the point on the face
/// within 1% of T of that distance), else from the nearest of its edges and vertices (which bounds the distance
/// above).</param>
public readonly record struct MeetingEnd(double Parameter, Point3D Point, double Distance);

/// <summary>
/// One place where an edge meets a face: where it starts and ends (the run within the tolerance), its kind, a point (where
/// a crossing changes side, else the nearest place found), and the side.
/// </summary>
/// <param name="Kind">Crossing, touch or stretch.</param>
/// <param name="Start">Where the run starts; on a closed edge a run across its seam starts near the range's end.</param>
/// <param name="End">Where it ends.</param>
/// <param name="Point">A crossing's point, or a touch's or stretch's nearest place found.</param>
/// <param name="Side">A crossing's side after it; a touch's side; a stretch's side at its two ends (taken there only: within
/// the tolerance throughout, crossings inside a stretch mean nothing).</param>
/// <param name="Flags">What else is known.</param>
public sealed record EdgeFaceMeeting(MeetingKind Kind, MeetingEnd Start, MeetingEnd End, MeetingEnd Point, FaceSide Side, MeetingFlags Flags);
