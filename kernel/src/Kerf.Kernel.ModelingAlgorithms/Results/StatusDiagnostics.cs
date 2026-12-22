// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Features;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Offsets;
using OffsetDiagnostics = Kerf.Offsets.OffsetDiagnostics;

namespace Kerf.Engine.Foundation;

/// <summary>
/// The bridge from the modelling algorithms' status enums to diagnostics (phase10-plan.md 2.5): each failing status is
/// an error with a stable code and a plain message; a status that says the work was done is null. docs/api/diagnostics.md
/// lists the codes.
/// </summary>
internal static class StatusDiagnostics
{
    /// <summary>The error a wire builder's status reports, or null if it built the wire.</summary>
    public static Diagnostic? ToDiagnostic(WireError status) => status switch
    {
        WireError.WireDone => null,
        WireError.EmptyWire => Error(ConstructionDiagnostics.EmptyWire, "The wire has no edges."),
        WireError.DisconnectedWire => Error(ConstructionDiagnostics.WireNotConnected, "An edge isn't connected to the rest of the wire."),
        WireError.NonManifoldWire => Error(ConstructionDiagnostics.NonManifoldWire, "The edges branch: more than two meet at a vertex."),
        _ => Unknown(status),
    };

    /// <summary>The error an edge builder's status reports, or null if it built the edge.</summary>
    public static Diagnostic? ToDiagnostic(EdgeError status) => status switch
    {
        EdgeError.EdgeDone => null,
        EdgeError.PointProjectionFailed => Error(ConstructionDiagnostics.PointProjectionFailed, "An end point couldn't be projected onto the curve."),
        EdgeError.ParameterOutOfRange => Error(ConstructionDiagnostics.ParameterOutOfRange, "An end parameter is outside the curve's range."),
        EdgeError.DifferentPointsOnClosedCurve => Error(ConstructionDiagnostics.DifferentPointsOnClosedCurve, "The end points of an edge on a closed curve differ where they should coincide."),
        EdgeError.PointWithInfiniteParameter => Error(ConstructionDiagnostics.PointWithInfiniteParameter, "An end point was given at an infinite parameter."),
        EdgeError.DifferentsPointAndParameter => Error(ConstructionDiagnostics.PointAndParameterDiffer, "An end point isn't at the curve's point for its parameter."),
        EdgeError.LineThroughIdenticPoints => Error(ConstructionDiagnostics.LineThroughIdenticalPoints, "A line can't pass through two identical points."),
        EdgeError.PieceTooShort => Error(ConstructionDiagnostics.PieceTooShort, "The piece of the curve asked for spans less of its parameter than the kernel resolves: a piece that short of a periodic curve can't be told from the whole curve."),
        _ => Unknown(status),
    };

    /// <summary>The error a face builder's status reports, or null if it built the face.</summary>
    public static Diagnostic? ToDiagnostic(FaceError status) => status switch
    {
        FaceError.FaceDone => null,
        FaceError.NoFace => Error(ConstructionDiagnostics.NoFace, "No face was built: the input gave no surface."),
        FaceError.NotPlanar => Error(ConstructionDiagnostics.NotPlanar, "The wire isn't planar, so no plane holds it."),
        FaceError.CurveProjectionFailed => Error(ConstructionDiagnostics.CurveProjectionFailed, "An edge's curve couldn't be projected onto the surface."),
        FaceError.ParametersOutOfRange => Error(ConstructionDiagnostics.ParametersOutOfRange, "The parameters are outside the surface's range."),
        FaceError.ParametersTooClose => Error(ConstructionDiagnostics.PieceTooShort, "The piece of the surface asked for spans less of a periodic parameter than the kernel resolves: a piece that narrow can't be told from the whole period."),
        _ => Unknown(status),
    };

    /// <summary>The error a shell builder's status reports, or null if it built the shell.</summary>
    public static Diagnostic? ToDiagnostic(ShellError status) => status switch
    {
        ShellError.ShellDone => null,
        ShellError.EmptyShell => Error(ConstructionDiagnostics.EmptyShell, "The shell has no faces."),
        ShellError.DisconnectedShell => Error(ConstructionDiagnostics.DisconnectedShell, "A face isn't connected to the rest of the shell."),
        ShellError.ShellParametersOutOfRange => Error(ConstructionDiagnostics.ShellParametersOutOfRange, "The parameters are outside the surface's range."),
        _ => Unknown(status),
    };

    /// <summary>The error a pipe's status reports, or null if it built the pipe.</summary>
    public static Diagnostic? ToDiagnostic(PipeError status) => status switch
    {
        PipeError.PipeDone => null,
        PipeError.PipeNotDone => Error(ConstructionDiagnostics.PipeNotDone, "The sweep couldn't be built."),
        PipeError.PlaneNotIntersectGuide => Error(ConstructionDiagnostics.PlaneNotIntersectingGuide, "A section's plane doesn't meet the guide."),
        PipeError.ImpossibleContact => Error(ConstructionDiagnostics.ImpossibleContact, "The profile can't keep contact with the guide."),
        _ => Unknown(status),
    };

    /// <summary>The error a loft's status reports, or null if it built the loft.</summary>
    public static Diagnostic? ToDiagnostic(ThruSectionErrorStatus status) => status switch
    {
        ThruSectionErrorStatus.ThruSectionErrorStatus_Done => null,
        ThruSectionErrorStatus.ThruSectionErrorStatus_NotDone => Error(ConstructionDiagnostics.LoftNotDone, "The loft couldn't be built."),
        ThruSectionErrorStatus.ThruSectionErrorStatus_NotSameTopology => Error(ConstructionDiagnostics.LoftSectionsDiffer, "The sections don't have the same number of edges, or are mixed open and closed."),
        ThruSectionErrorStatus.ThruSectionErrorStatus_ProfilesInconsistent => Error(ConstructionDiagnostics.LoftSectionsInconsistent, "The sections are inconsistent: a vertex is given where a wire is needed, or the reverse."),
        ThruSectionErrorStatus.ThruSectionErrorStatus_WrongUsage => Error(ConstructionDiagnostics.LoftWrongUsage, "A vertex section is allowed only first or last."),
        ThruSectionErrorStatus.ThruSectionErrorStatus_Null3DCurve => Error(ConstructionDiagnostics.LoftNullCurve, "An edge of a section has no 3D curve."),
        ThruSectionErrorStatus.ThruSectionErrorStatus_Failed => Error(ConstructionDiagnostics.LoftFailed, "The loft's surfaces couldn't be built."),
        _ => Unknown(status),
    };

    /// <summary>The error a fillet or chamfer's status reports, or null if it built them.</summary>
    public static Diagnostic? ToDiagnostic(ErrorStatus status) => status switch
    {
        ErrorStatus.Ok => null,
        ErrorStatus.Error => Error(FilletDiagnostics.Failed, "The fillet couldn't be built."),
        ErrorStatus.WalkingFailure => Error(FilletDiagnostics.WalkingFailed, "The fillet's surface couldn't be followed along the edges."),
        ErrorStatus.StartsolFailure => Error(FilletDiagnostics.NoStartingSolution, "No starting point was found for the fillet's surface."),
        ErrorStatus.TwistedSurface => Error(FilletDiagnostics.TwistedSurface, "The fillet's surface would be twisted."),
        ErrorStatus.EnvelopeCorner => Error(FilletDiagnostics.RadiusChangesAtACorner, "The fillet's radius is changing where the path of the rolling ball's center has a corner (where its edges' curvature jumps, where the ball comes to rest on an edge or leaves it, or where the radius's rate of change jumps): the surface the ball sweeps has a piece of the ball or a crease there, which couldn't be built. The same is said where the law and the edges have no such corner but the round's surfaces came out with one too flat to tell from none, which happens with a law of many steep spans and on long chains of lines and arcs: a gentler law, or fewer edges at a time, may build."),
        _ => Unknown(status),
    };

    /// <summary>
    /// The warning for a fillet of changing radius whose surface has a crease of the angle given (radians) between its
    /// faces' normals, its middle at <paramref name="at"/>, or null where that is within the angular tolerance. Kerf's
    /// own (unit 15AK3): the crease is the swept surface's, so the fillet is right, and not smooth.
    /// </summary>
    public static Diagnostic? FilletCreased(double angle, double angularTolerance, in Kerf.Geometry.Point3D at) =>
        angle > angularTolerance
            ? Diagnostic.Warning(FilletDiagnostics.Creased, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The fillet's surface has a crease of {angle * 180.0 / Math.PI:0.##} degrees at ({at.X:0.###}, {at.Y:0.###}, {at.Z:0.###}): its radius is changing where the path of the rolling ball's center has a corner, and the surface the ball sweeps isn't smooth there."))
            : null;

    /// <summary>The error a 3D offset's status reports, or null if it built the offset.</summary>
    public static Diagnostic? ToDiagnostic(Offsets.Error status) => status switch
    {
        Offsets.Error.NoError => null,
        Offsets.Error.UnknownError => Error(OffsetDiagnostics.Failed, "The offset couldn't be built."),
        Offsets.Error.BadNormalsOnGeometry => Error(OffsetDiagnostics.BadNormals, "A face's normal is undefined somewhere."),
        Offsets.Error.C0Geometry => Error(OffsetDiagnostics.C0Geometry, "A face's surface is only C0 continuous, so it can't be offset."),
        Offsets.Error.NullOffset => Error(OffsetDiagnostics.NullOffset, "The offset distance is zero."),
        Offsets.Error.NotConnectedShell => Error(OffsetDiagnostics.NotConnectedShell, "The shell's faces aren't connected."),
        Offsets.Error.CannotTrimEdges => Error(OffsetDiagnostics.CannotTrimEdges, "The offset's edges couldn't be trimmed."),
        Offsets.Error.CannotFuseVertices => Error(OffsetDiagnostics.CannotFuseVertices, "The offset's vertices couldn't be fused."),
        Offsets.Error.CannotExtentEdge => Error(OffsetDiagnostics.CannotExtendEdge, "An offset edge couldn't be extended."),
        Offsets.Error.UserBreak => Error(OffsetDiagnostics.UserBreak, "The offset was stopped."),
        Offsets.Error.MixedConnectivity => Error(OffsetDiagnostics.MixedConnectivity, "Faces meet along an edge partly tangent and partly not."),
        _ => Unknown(status),
    };

    /// <summary>The error a simple offset's status reports, or null if it built the offset.</summary>
    public static Diagnostic? ToDiagnostic(SimpleOffsetStatus status) => status switch
    {
        SimpleOffsetStatus.OK => null,
        SimpleOffsetStatus.NullInputShape => Error(OffsetDiagnostics.NullInput, "The shape to offset is null."),
        SimpleOffsetStatus.ErrorOffsetComputation => Error(OffsetDiagnostics.ComputationFailed, "The offset surfaces couldn't be computed."),
        SimpleOffsetStatus.ErrorWallFaceComputation => Error(OffsetDiagnostics.WallFaceFailed, "The solid's wall faces couldn't be built."),
        SimpleOffsetStatus.ErrorInvalidNbShells => Error(OffsetDiagnostics.InvalidShellCount, "The offset doesn't have one shell."),
        SimpleOffsetStatus.ErrorNonClosedShell => Error(OffsetDiagnostics.NonClosedShell, "The offset's shell isn't closed."),
        _ => Unknown(status),
    };

    /// <summary>The error a feature's status reports (BRepFeat's own description as the message), or null if it is OK.</summary>
    public static Diagnostic? ToDiagnostic(StatusError status) =>
        status == StatusError.OK
            ? null
            : Enum.IsDefined(status)
                // A family made at run time: BRepFeat's statuses, feature.<status> (DiagnosticCodeNamingTests lists it)
                ? Error(new DiagnosticCode("feature." + FailureDiagnostics.Kebab(status.ToString())), BRepFeat.Description(status) + ".")
                : Unknown(status);

    private static Diagnostic Error(DiagnosticCode code, string message) => Diagnostic.Error(code, message);

    // A value outside the enum: a fault, not a status OCCT defines
    private static Diagnostic Unknown<TEnum>(TEnum status) where TEnum : struct, Enum =>
        Diagnostic.Error(DiagnosticCode.EngineFault, $"An unknown {typeof(TEnum).Name} status ({status}).");
}
