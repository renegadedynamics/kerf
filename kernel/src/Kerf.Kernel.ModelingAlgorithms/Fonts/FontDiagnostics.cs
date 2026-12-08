// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Fonts;

/// <summary>The codes of fonts and text: <c>font.*</c>, one property per code (design-rules 1, N7).</summary>
public static class FontDiagnostics
{
    /// <summary>A font past a <see cref="FontReadLimits"/> limit: <c>font.limit-exceeded</c>.</summary>
    public static DiagnosticCode LimitExceeded { get; } = new("font.limit-exceeded");

    /// <summary>Data that isn't a font, or a font damaged past reading: <c>font.malformed</c>.</summary>
    public static DiagnosticCode Malformed { get; } = new("font.malformed");

    /// <summary>A character the font has no glyph for: <c>font.missing-glyph</c>. The message says which.</summary>
    public static DiagnosticCode MissingGlyph { get; } = new("font.missing-glyph");

    /// <summary>A font was replaced by another: a family the library hasn't, a style the family hasn't, or a font file it
    /// can't read: <c>font.substituted</c>. The message says which was asked for and which is used.</summary>
    public static DiagnosticCode Substituted { get; } = new("font.substituted");

    /// <summary>Text with nothing to draw: empty, or only spaces and line breaks: <c>font.text-empty</c>.</summary>
    public static DiagnosticCode TextEmpty { get; } = new("font.text-empty");

    /// <summary>A font in a form the reader doesn't read (WOFF, CFF2, Type 1, bitmaps only): <c>font.unsupported</c>.</summary>
    public static DiagnosticCode Unsupported { get; } = new("font.unsupported");
}
