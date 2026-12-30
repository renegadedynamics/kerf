// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Features;

/// <summary>The codes of features: drafts, extrusions to a face, and the like: <c>feature.*</c>, one property per code (design-rules 1, N7).</summary>
public static class FeatureDiagnostics
{
    /// <summary>A face can't be drafted: <c>feature.draft-face-failed</c>, with the face.</summary>
    public static DiagnosticCode DraftFaceFailed { get; } = new("feature.draft-face-failed");

    /// <summary>
    /// Faces that <see cref="FaceSplits.SplitFaces"/> couldn't divide: nothing given reaches inside one, or a piece of it bounds
    /// nothing (it ends inside the face, or joins its outline to a hole). The faces are its shapes: <c>feature.not-split</c>.
    /// </summary>
    public static DiagnosticCode NotSplit { get; } = new("feature.not-split");

    /// <summary>A warning on <see cref="FaceSplits.SplitFaces"/>: a face given wasn't divided, while another was, and is as it
    /// was; or one of the bodies to split by crosses a face, which others may divide, and no cut of it was found. The face is its shape:
    /// <c>feature.face-not-split</c>.</summary>
    public static DiagnosticCode FaceNotSplit { get; } = new("feature.face-not-split");

    /// <summary>
    /// A warning: the feature's result was made by Kerf's own Boolean of the shape and the feature's prism, where the engine's
    /// was wrong, and its history is that Boolean's, of the shape and the prism: the faces the profile's edges generated aren't
    /// in it: <c>feature.history-incomplete</c>.
    /// </summary>
    public static DiagnosticCode HistoryIncomplete { get; } = new("feature.history-incomplete");

    /// <summary>A warning: a draft whose faces may now pass through each other: a shell's, two of them named, as that is looked for only in a solid
    /// (decision 88305), or a solid's where it couldn't be settled, the reason given (decision 88302): <c>feature.unverified</c>.</summary>
    public static DiagnosticCode Unverified { get; } = new("feature.unverified");

    /// <summary>The feature failed without saying why: <c>feature.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("feature.failed");
}
