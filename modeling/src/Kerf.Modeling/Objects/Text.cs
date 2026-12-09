using Kerf.Fonts;

namespace Kerf.Modeling;

/// <summary>
/// Text: a sketch of a string's faces in a font, at a size, the holes in letters as holes (build123d's <c>Text</c>, over
/// the kernel's managed font reader, unit 13E). Extrude it to emboss or engrave.
/// </summary>
/// <remarks>
/// <para>A font is found by family and <see cref="Kerf.Fonts.FontStyle"/> among the fonts installed for everyone and for
/// this user, or read from <c>fontPath</c>. build123d asks for Arial by default; where it isn't installed, and for any
/// family that isn't, Kerf's own Liberation Sans stands in, which has Arial's advance widths, with a warning
/// (<see cref="ModelShape.Warnings"/>), as build123d warns. An italic a family hasn't is its upright style slanted 10°, as OCCT
/// synthesises one.</para>
/// <para><c>textAlign</c> places the text against its insertion point: across, each line left, centred or right; up and
/// down, the first line's top (<see cref="TextAlign.Top"/>), the first baseline (<see cref="TextAlign.TopFirstLine"/>),
/// the block's centre or the last baseline. <c>align</c> then aligns the text's bounding box, as other sketch objects'
/// does. Lines break at line feeds; tabs advance to stops eight characters apart.</para>
/// <para>Along a <c>path</c>, each character is placed with the bottom centre of its box on the path at
/// <c>positionOnPath</c> (0 to 1 along it) plus its distance from the text's start, turned to the path's tangent there.</para>
/// <para>A single-stroke font (an engraving font, whose family starts with "olf " or says "SingleLine", as build123d's
/// is) draws strokes, which are outlined to <c>singleLineWidth</c> and fused.</para>
/// </remarks>
public class Text : BaseSketchObject
{
    /// <summary>
    /// <see cref="Text"/> as a result rather than an exception (decision 52001): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. The failure has the kernel's code,
    /// <c>font.missing-glyph</c> naming the characters, <c>font.text-empty</c>, <c>kerf.invalid-input</c> for a size that isn't
    /// positive, <c>font.malformed</c> or <c>font.limit-exceeded</c> for a font file that can't be read, <c>kerf.invalid-result</c>
    /// carrying the text where a glyph's face isn't valid, or <see cref="ModelingDiagnostics.TextFailed"/>; a font replaced by
    /// Liberation Sans is a success with the warning <c>font.substituted</c>. A text carried by a failure (one whose face
    /// isn't valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Text&gt;</c> holds only a Text, so
    /// <c>TryGetInvalid</c> is false (decision 52001); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <param name="text">The text; line feeds break it into lines.</param>
    /// <param name="fontSize">The font's size: an em, in model units.</param>
    /// <param name="font">The font's family; with <paramref name="fontPath"/>, which of the file's fonts, else its first.</param>
    /// <param name="fontPath">A font file (<c>.ttf</c>, <c>.otf</c>, <c>.ttc</c>) to read the font from.</param>
    /// <param name="fontStyle">The style.</param>
    /// <param name="textAlign">Across (Left, Center, Right) and up and down (Bottom, Center, Top, TopFirstLine); centred
    /// both ways by default.</param>
    /// <param name="align">How to align the text's bounding box; by default it isn't.</param>
    /// <param name="path">An edge or wire for the text to follow.</param>
    /// <param name="positionOnPath">Where along <paramref name="path"/> the text starts, 0 to 1.</param>
    /// <param name="singleLineWidth">The width of a single-stroke font's strokes; 4% of the size by default.</param>
    /// <param name="rotation">An angle in degrees to rotate the text about Z.</param>
    /// <exception cref="ArgumentNullException"><paramref name="text"/> or <paramref name="font"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="singleLineWidth"/> isn't positive, or an alignment is for the
    /// other direction.</exception>
    /// <exception cref="FileNotFoundException"><paramref name="fontPath"/> doesn't exist.</exception>
    public static Result<Text> Make(string text, double fontSize, string font = "Arial", string? fontPath = null,
                                    FontStyle fontStyle = FontStyle.Regular, (TextAlign Horizontal, TextAlign Vertical)? textAlign = null,
                                    Alignment? align = null, IShape1D? path = null, double positionOnPath = 0.0, double? singleLineWidth = null,
                                    Angle rotation = default)
    {
        ArgumentNullException.ThrowIfNull(text);
        ArgumentNullException.ThrowIfNull(font);
        // The warnings raised while it is made (font.substituted) on the result, as the constructor raises them
        return Failures.TryWarned(null, () => new Text(text, fontSize, font, fontPath, fontStyle, textAlign, align, path, positionOnPath,
                                                       singleLineWidth, rotation));
    }

    /// <summary>
    /// Text of <paramref name="text"/> at <paramref name="fontSize"/> (the em's height in model units), in the font named
    /// <paramref name="font"/> or read from <paramref name="fontPath"/>.
    /// </summary>
    /// <param name="text">The text; line feeds break it into lines.</param>
    /// <param name="fontSize">The font's size: an em, in model units.</param>
    /// <param name="font">The font's family; with <paramref name="fontPath"/>, which of the file's fonts, else its first.</param>
    /// <param name="fontPath">A font file (<c>.ttf</c>, <c>.otf</c>, <c>.ttc</c>) to read the font from.</param>
    /// <param name="fontStyle">The style.</param>
    /// <param name="textAlign">Across (Left, Center, Right) and up and down (Bottom, Center, Top, TopFirstLine); centred
    /// both ways by default.</param>
    /// <param name="align">How to align the text's bounding box; by default it isn't.</param>
    /// <param name="path">An edge or wire for the text to follow.</param>
    /// <param name="positionOnPath">Where along <paramref name="path"/> the text starts, 0 to 1.</param>
    /// <param name="singleLineWidth">The width of a single-stroke font's strokes; 4% of the size by default.</param>
    /// <param name="rotation">An angle in degrees to rotate the text about Z.</param>
    /// <exception cref="ArgumentNullException"><paramref name="text"/> or <paramref name="font"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="singleLineWidth"/> isn't positive, or an alignment is for the
    /// other direction.</exception>
    /// <exception cref="FileNotFoundException"><paramref name="fontPath"/> doesn't exist.</exception>
    /// <exception cref="ModelingException">
    /// The text can't be made: it is empty, a character has no glyph in the font (the message says which), the size isn't
    /// positive, the font file can't be read, or a glyph's face isn't valid. The codes are the kernel's
    /// (<c>font.missing-glyph</c>, <c>font.malformed</c>…); <see cref="Make"/> gives the same as a result.
    /// </exception>
    public Text(string text, double fontSize, string font = "Arial", string? fontPath = null, FontStyle fontStyle = FontStyle.Regular,
        (TextAlign Horizontal, TextAlign Vertical)? textAlign = null, Alignment? align = null, IShape1D? path = null,
        double positionOnPath = 0.0, double? singleLineWidth = null, Angle rotation = default)
        : this(new Deferred<Made>(() => BuildShape(text, fontSize, font, fontPath, fontStyle, textAlign ?? (Kerf.Fonts.TextAlign.Center, Kerf.Fonts.TextAlign.Center), align, path,
                    positionOnPath, singleLineWidth)), rotation, text, fontSize, fontStyle, textAlign, align, path, positionOnPath)
    {
    }

    // The text made as the constructor's step (a font put in for one not installed is the object's warning), what it was
    // made with kept beside it
    private Text(Deferred<Made> making, Angle rotation, string text, double fontSize, FontStyle fontStyle,
        (TextAlign, TextAlign)? textAlign, Alignment? align, IShape1D? path, double positionOnPath)
        : base(() => making.Make().Shape, rotation)
    {
        var made = making.Made;
        Content = text;
        FontSize = fontSize;
        FontName = made.Font;
        FontPath = made.FontPath;
        FontStyle = fontStyle;
        TextAlign = textAlign ?? (Kerf.Fonts.TextAlign.Center, Kerf.Fonts.TextAlign.Center);
        Align = align is { } a ? TwoAxes(a) : null;
        TextPath = path;
        PositionOnPath = positionOnPath;
        SingleLineWidth = made.SingleLineWidth;
    }

    /// <summary>The text.</summary>
    public string Content { get; }

    /// <summary>The font's size.</summary>
    public double FontSize { get; }

    /// <summary>The font used: its family, which may not be the one asked for (build123d's resolved <c>font</c>).</summary>
    public string FontName { get; }

    /// <summary>The file of the font used, or null for Kerf's own Liberation Sans (build123d's resolved <c>font_path</c>).</summary>
    public string? FontPath { get; }

    /// <summary>The style asked for.</summary>
    public FontStyle FontStyle { get; }

    /// <summary>The alignment against the insertion point, across and up and down.</summary>
    public (TextAlign Horizontal, TextAlign Vertical) TextAlign { get; }

    /// <summary>How the text's bounding box was aligned, or null.</summary>
    public Alignment? Align { get; }

    /// <summary>The path the text follows, or null.</summary>
    public IShape1D? TextPath { get; }

    /// <summary>Where along the path the text starts.</summary>
    public double PositionOnPath { get; }

    /// <summary>The width of a single-stroke font's strokes.</summary>
    public double SingleLineWidth { get; }

    private readonly record struct Made(Shape Shape, string Font, string? FontPath, double SingleLineWidth);

    private static Made BuildShape(string txt, double fontSize, string font, string? fontPath, FontStyle style, (TextAlign H, TextAlign V) textAlign,
        Alignment? align, IShape1D? path, double positionOnPath, double? singleLineWidth)
    {
        ArgumentNullException.ThrowIfNull(txt);
        ArgumentNullException.ThrowIfNull(font);
        double width = singleLineWidth ?? 0.04 * fontSize;
        if (singleLineWidth is { } w && !(w > 0.0))
            throw new ArgumentException($"single_line_width ({w}) must be greater than 0", nameof(singleLineWidth));
        if (textAlign.H is not (Kerf.Fonts.TextAlign.Left or Kerf.Fonts.TextAlign.Center or Kerf.Fonts.TextAlign.Right))
            throw new ArgumentException($"Horizontal TextAlign must be Left, Center, or Right. Got {textAlign.H}", nameof(textAlign));
        if (textAlign.V is not (Kerf.Fonts.TextAlign.Bottom or Kerf.Fonts.TextAlign.Center or Kerf.Fonts.TextAlign.Top or Kerf.Fonts.TextAlign.TopFirstLine))
            throw new ArgumentException($"Vertical TextAlign must be Bottom, Center, Top, or TopFirstLine. Got {textAlign.V}", nameof(textAlign));

        var (resolved, entryPath) = Resolve(font, fontPath, style);
        bool slanted = style is FontStyle.Italic or FontStyle.BoldItalic && resolved.Style is not (FontStyle.Italic or FontStyle.BoldItalic);
        bool singleStroke = IsSingleStroke(resolved);
        var options = new TextOptions
        {
            HorizontalAlignment = textAlign.H,
            VerticalAlignment = textAlign.V,
            Slant = Angle.FromDegrees(slanted ? 10.0 : 0.0),
            SingleStroke = singleStroke,
        };
        Shape text = Failures.Get(TextShapes.Make(resolved, txt, fontSize, options), () => "text");

        // Align the text from its bounding box, then place each character along the path
        if (align is { } a)
            text = text.Moved(Placement.Translation(text.BoxWithWarnings().AlignmentOffset(TwoAxes(a))));
        if (path is not null)
            text = TopoUtil.MakeCompoundOf([.. text.Children.Select(glyph => OnPath(glyph, path, positionOnPath))]);
        if (singleStroke)
            text = Outlined(text, width);
        return new Made(text, resolved.FamilyName, entryPath, width);
    }

    // The font asked for: from the file, choosing the face by family (else the file's first), or installed; Liberation
    // Sans where it isn't, with the library's warning
    private static (Kerf.Fonts.Font Font, string? Path) Resolve(string family, string? fontPath, FontStyle style)
    {
        FontLibrary library;
        string name = family;
        if (fontPath is not null)
        {
            if (!File.Exists(fontPath))
                throw new FileNotFoundException($"No font file at {fontPath}", fontPath);
            IReadOnlyList<Kerf.Fonts.Font> fonts;
            using (var stream = File.OpenRead(fontPath))
                fonts = Failures.Get(Kerf.Fonts.Font.ReadCollection(stream), () => $"font {fontPath}");
            library = FontLibrary.FromFonts(fonts);
            if (!library.HasFamily(family) && library.Fonts.Count > 0)
                name = library.Fonts[0].Family;
        }
        else
        {
            library = FontLibrary.System;
        }

        var found = library.Find(name, style);
        foreach (var warning in found.Diagnostics)
            WarningLog.Raise(warning);
        var resolved = found.Value;
        string? path = fontPath ?? library.Fonts.FirstOrDefault(e => ReferenceEquals(e.Path, null) is false
                                                                   && string.Equals(e.Family, name, StringComparison.OrdinalIgnoreCase)
                                                                   && e.Style == resolved.Style)?.Path;
        if (ReferenceEquals(resolved, FontLibrary.Default(resolved.Style)) && fontPath is null)
            path = null;
        return (resolved, path);
    }

    // build123d flags its own engraving font, and OCCT's font manager any whose name starts "olf "
    private static bool IsSingleStroke(Kerf.Fonts.Font font) =>
        font.FamilyName.StartsWith("olf ", StringComparison.OrdinalIgnoreCase)
        || font.FamilyName.Contains("SingleLine", StringComparison.OrdinalIgnoreCase);

    // build123d's position_glyph: the glyph's bottom centre to the path at the start plus its distance along the text,
    // turned to the path's tangent there
    private static Shape OnPath(Shape glyph, IShape1D path, double position)
    {
        var box = glyph.BoxWithWarnings();
        double centre = (box.Minimum.X + box.Maximum.X) / 2;
        double along = position + centre / path.Length;
        var tangent = path.TangentAt(along);
        double angle = Math.Atan2(tangent.Y, tangent.X) * 180.0 / Math.PI;
        var at = path.PositionAt(along);
        var placement = Placement.TurnedAt(at, new Direction3D(0, 0, 1), Angle.FromDegrees(angle)) * Placement.Translation(new Vector3D(-centre, 0, 0));
        return glyph.Moved(placement);
    }

    // build123d's outline of a single-stroke font's strokes: each edge offset by half the width all round, made a face,
    // and the faces fused
    private static Shape Outlined(Shape strokes, double width)
    {
        var faces = new List<Face>();
        foreach (var edge in strokes.AllEdges())
        {
            var outline = edge.Offset2D(width / 2);
            var wires = OneD.EdgesToWires(outline.Edges().Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);
            // One stroke's outline is one loop; any more and part of the stroke would be lost (unit 16F)
            if (wires.Count != 1)
                throw Failures.Expected(ModelingDiagnostics.TextFailed,
                    $"single_line_width ({width}) is too large for the text: a stroke's outline came out in {wires.Count} pieces. Try a smaller width");
            var face = FaceExtensions.MakeFromWires(wires[0], null, null);
            faces.Add(face.NormalAt().Z < 0 ? face.Reversed() : face);
        }

        if (faces.Count == 0)
            return strokes;
        var fused = Failures.Get(new Sketch().Add(faces.Select(f => (Shape)f)), () => "text strokes");
        if (fused.Faces().Any(f => !f.IsValid))
            throw Failures.Expected(ModelingDiagnostics.TextFailed,
                $"single_line_width ({width}) is too large for the text and produces invalid faces. Try a smaller width");
        return fused.Shape;
    }
}
