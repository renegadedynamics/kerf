// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Features;

/// <summary>The codes of features: drafts, extrusions to a face, and the like: <c>feature.*</c>, one property per code (design-rules 1, N7).</summary>
public static class FeatureDiagnostics
{
    /// <summary>A face can't be drafted: <c>feature.draft-face-failed</c>, with the face.</summary>
    public static DiagnosticCode DraftFaceFailed { get; } = new("feature.draft-face-failed");

    /// <summary>The feature failed without saying why: <c>feature.failed</c>.</summary>
    public static DiagnosticCode Failed { get; } = new("feature.failed");
}
