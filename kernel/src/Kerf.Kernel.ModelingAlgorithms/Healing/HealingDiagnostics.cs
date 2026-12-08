// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Healing;

/// <summary>The codes of healing: fixing, sewing, simplifying and converting shapes: <c>healing.*</c>, one property per code (design-rules 1, N7).</summary>
public static class HealingDiagnostics
{
    /// <summary>A conversion to B-splines that failed: <c>healing.conversion-failed</c>.</summary>
    public static DiagnosticCode ConversionFailed { get; } = new("healing.conversion-failed");

    /// <summary>A fix that failed: <c>healing.fix-failed</c>.</summary>
    public static DiagnosticCode FixFailed { get; } = new("healing.fix-failed");

    /// <summary>Sewing that failed: <c>healing.sewing-failed</c>.</summary>
    public static DiagnosticCode SewingFailed { get; } = new("healing.sewing-failed");

    /// <summary>A shell that doesn't make a solid: <c>healing.shell-not-closed</c>.</summary>
    public static DiagnosticCode ShellNotClosed { get; } = new("healing.shell-not-closed");

    /// <summary>Unifying that failed: <c>healing.simplify-failed</c>.</summary>
    public static DiagnosticCode SimplifyFailed { get; } = new("healing.simplify-failed");
}
