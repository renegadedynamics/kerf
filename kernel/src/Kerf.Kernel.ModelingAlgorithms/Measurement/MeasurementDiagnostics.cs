// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>The codes of measurement: distances, properties, boxes and classification: <c>measurement.*</c>, one property per code (design-rules 1, N7).</summary>
public static class MeasurementDiagnostics
{
    /// <summary>
    /// The code of an area, volume or center that couldn't be confirmed to the precision asked for:
    /// <c>measurement.accuracy-unconfirmed</c> (decision 2460). The message names the face and why.
    /// </summary>
    public static DiagnosticCode AccuracyUnconfirmed { get; } = new("measurement.accuracy-unconfirmed");

    /// <summary>
    /// The code of the warning an area, volume or centre asked for with <c>MassOptions.Tolerance</c> 0, or 1 or more, carries
    /// where a face was measured by OCCT's fixed Gauss points, unchecked, and isn't a plane, cylinder, cone, sphere or torus,
    /// or is bounded by a B-spline or Bézier edge: <c>measurement.accuracy-unchecked</c> (decisions 3092, 3094). Such a
    /// figure can be several per cent out (more than 20% where a spline has a short span); the figure is given as it is, with
    /// the values <c>faces</c> (how many such faces) and <c>tolerance</c> (the tolerance asked), and the faces. A tolerance
    /// above 0 and below 1 gives a figure confirmed to it.
    /// </summary>
    public static DiagnosticCode AccuracyUnchecked { get; } = new("measurement.accuracy-unchecked");

    /// <summary>The code of the warning: <c>measurement.box-fallback</c>.</summary>
    public static DiagnosticCode BoxFallback { get; } = new("measurement.box-fallback");

    /// <summary>The code of a measured box's note: <c>measurement.box-measured</c>, public as the kernel's
    /// <c>MeasurementDiagnostics.BoxMeasured</c>.</summary>
    public static DiagnosticCode BoxMeasured { get; } = new("measurement.box-measured");

    /// <summary>The code of the failure a box that isn't known gives where its size is asked: <c>measurement.box-unknown</c>,
    /// public as the kernel's <c>MeasurementDiagnostics.BoxUnknown</c>, beside the other measurement codes.</summary>
    public static DiagnosticCode BoxUnknown { get; } = new("measurement.box-unknown");

    /// <summary>
    /// The code of a point the solid classifier couldn't decide is inside, outside or on a solid:
    /// <c>measurement.classification-unknown</c> (decision 2941). Every line it tried touched a B-spline or Bézier face too
    /// closely to prove where it crosses, or proving it took more work than a point is given. <c>ClassifyPoint</c> and
    /// <c>Classify</c> say so as <see cref="Containment.Unknown"/>; the operations that classify points (Booleans, distances,
    /// offsets, fillets) fail with this code, and so does <c>IsOnFace</c>'s result.
    /// </summary>
    public static DiagnosticCode ClassificationUnknown { get; } = new("measurement.classification-unknown");

    /// <summary>
    /// The code of the warning a point's classification carries where the classifier failed unexpectedly:
    /// <c>measurement.classification-failed</c> (decision 97403). <c>ClassifyPoint</c> and <c>Classify</c> answer
    /// <see cref="Containment.Unknown"/> with this warning, whose message names the exception's type and message and where
    /// it was thrown, rather than let the exception out: a fault of the kernel, or a shape damaged past what it can read.
    /// </summary>
    public static DiagnosticCode ClassificationFailed { get; } = new("measurement.classification-failed");

    /// <summary>The code of a distance that couldn't be computed: <c>measurement.distance-failed</c>.</summary>
    public static DiagnosticCode DistanceFailed { get; } = new("measurement.distance-failed");

    /// <summary>
    /// The code of a distance that isn't proved the least: <c>measurement.distance-unproven</c> (decision 2736), a warning
    /// on the distance's result. The distance and its closest points are real (two points that far apart, one on each
    /// shape), so the least distance is no greater; a face near enough to be nearer couldn't be searched to the end (its
    /// surface's derivatives can't be bounded, an offset surface for one, or the search didn't settle within its budget),
    /// and the least distance is at least the value <c>lower</c>. The value <c>found</c> is the distance returned. It is
    /// also given, with <c>lower</c> 0, where a vertex of one shape within 0.001 of a solid's boundary couldn't be
    /// classified in the solid, so the shapes may overlap (decision 2792); and, with <c>lower</c> 0 and the value
    /// <c>across</c>, where a curved face is more than 1 km across, as the side of its boundary a point lies on isn't always
    /// told right there: only then may the least distance be greater than the one found (decision 89554).
    /// </summary>
    public static DiagnosticCode DistanceUnproven { get; } = new("measurement.distance-unproven");

    /// <summary>The code: <c>measurement.length-past-end</c>.</summary>
    public static DiagnosticCode LengthPastEnd { get; } = new("measurement.length-past-end");

    /// <summary>
    /// The code of an edge–face intersection that reached its work limit or its depth limit before every place was settled:
    /// <c>measurement.intersection-unsettled</c> (decision 3227). The value <c>parameter</c> is the edge curve's parameter
    /// where it stopped (none where it stopped reading the face). A depth limit names the coordinates' size and the longest
    /// piece against the tolerance; past the measured precision envelope it also has the values <c>tolerance</c> and
    /// <c>needed</c>, the least tolerance within the envelope. Never a partial answer.
    /// </summary>
    public static DiagnosticCode IntersectionUnsettled { get; } = new("measurement.intersection-unsettled");

    /// <summary>
    /// The code of an edge–face intersection that couldn't tell whether a run of the edge near the face's surface is near
    /// the face itself, the point classifier leaving it undecided: <c>measurement.intersection-undecided</c> (decision 3226).
    /// The message names the point.
    /// </summary>
    public static DiagnosticCode IntersectionUndecided { get; } = new("measurement.intersection-undecided");

    /// <summary>
    /// The code of an edge–face intersection with a face or edge of a kind it can't certify (decision 3223), naming the
    /// kind: <c>measurement.intersection-unsupported</c>.
    /// </summary>
    public static DiagnosticCode IntersectionUnsupported { get; } = new("measurement.intersection-unsupported");

    /// <summary>
    /// The code of the warning an edge–face intersection gives where a touch may be two crossings that couldn't be told
    /// apart within the work limit: <c>measurement.intersection-may-be-two</c> (decision 3228).
    /// </summary>
    public static DiagnosticCode IntersectionMayBeTwo { get; } = new("measurement.intersection-may-be-two");
}
