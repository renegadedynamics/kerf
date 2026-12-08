// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Drawing;

/// <summary>The codes of drawing: projections, sheets, and the pictures and files made of them: <c>drawing.*</c>, one property per code (design-rules 1, N7).</summary>
public static class DrawingDiagnostics
{
    /// <summary>The code of a warning that the polygonal algorithm's mesh is missing faces:
    /// <c>drawing.faces-not-meshed</c>.</summary>
    public static DiagnosticCode FacesNotMeshed { get; } = new("drawing.faces-not-meshed");

    /// <summary>The code of a picture that couldn't be written: <c>drawing.png-write-failed</c>.</summary>
    public static DiagnosticCode PngWriteFailed { get; } = new("drawing.png-write-failed");

    /// <summary>The code of a projection that failed: <c>drawing.projection-failed</c>.</summary>
    public static DiagnosticCode ProjectionFailed { get; } = new("drawing.projection-failed");

    /// <summary>The code of a picture that couldn't be made: <c>drawing.render-failed</c>.</summary>
    public static DiagnosticCode RenderFailed { get; } = new("drawing.render-failed");

    /// <summary>A view or a note that doesn't fit: outside the border, over the title block, or past its cell
    /// (a warning): <c>drawing.sheet-overflow</c>.</summary>
    public static DiagnosticCode SheetOverflow { get; } = new("drawing.sheet-overflow");

    /// <summary>The code of a drawing that couldn't be written: <c>drawing.svg-write-failed</c>.</summary>
    public static DiagnosticCode SvgWriteFailed { get; } = new("drawing.svg-write-failed");

    /// <summary>The code of a drawing the sight-line check found wrong: a line drawn visible with the shapes in front of
    /// it, or hidden with nothing in front (<see cref="DrawingOptions.CheckVisibility"/>): <c>drawing.visibility-wrong</c>.</summary>
    public static DiagnosticCode VisibilityWrong { get; } = new("drawing.visibility-wrong");
}
