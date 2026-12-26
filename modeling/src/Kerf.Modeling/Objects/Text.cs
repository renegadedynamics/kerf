using Kerf.Fonts;

namespace Kerf.Modeling;

/// <summary>
/// Text: a sketch of a string's faces in a font, at a size, the holes in letters as holes (build123d's <c>Text</c>, over
/// the kernel's managed font reader, unit 13E). Extrude it to emboss or engrave.
/// </summary>
/// <remarks>
/// <para>A font is found by family and <see cref="Kerf.Fonts.FontStyle"/> among the fonts installed for everyone and for
/// this user, or read from <see cref="ModelTextOptions.FontPath"/>. The default is Liberation Sans, which Kerf carries, so
/// it is never missing and never replaced with a warning, as Arial was where it isn't installed; Liberation Sans without a
/// <see cref="ModelTextOptions.FontPath"/> is always Kerf's own copy, not one installed, so default text is the same shape
/// on every machine (decision 3109). A family that isn't installed is replaced by
/// Liberation Sans, which has Arial's advance widths, with a warning (<see cref="ModelShape.Warnings"/>), as build123d warns.
/// An italic a family hasn't is its upright style slanted 10°, as OCCT synthesises one.</para>
/// <para>The alignments place the text against its insertion point: across, each line left, centred or right; up and
/// down, the first line's top (<see cref="TextAlign.Top"/>), the first baseline (<see cref="TextAlign.TopFirstLine"/>),
/// the block's centre or the last baseline. <see cref="ModelTextOptions.Align"/> then aligns the text's bounding box, as
/// other sketch objects' does. Lines break at line feeds; tabs advance to stops eight characters apart.</para>
/// <para>Along a <see cref="ModelTextOptions.Path"/>, each character is placed with the bottom centre of its box on the
/// path at <see cref="ModelTextOptions.PositionOnPath"/> (0 to 1 along it) plus its distance from the text's start, turned
/// to the path's tangent there.</para>
/// <para>A single-stroke font (an engraving font, whose family starts with "olf " or says "SingleLine", as build123d's
/// is) draws strokes, which are outlined to <see cref="ModelTextOptions.SingleLineWidth"/> and fused.</para>
/// </remarks>
public class Text : BaseSketchObject
{
    /// <summary>
    /// <see cref="Text"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. The failure has the kernel's code,
    /// <c>font.missing-glyph</c> naming the characters, <c>font.text-empty</c>, <c>kerf.invalid-input</c> for a size that isn't
    /// positive, <c>font.malformed</c> or <c>font.limit-exceeded</c> for a font file that can't be read, <c>kerf.invalid-result</c>
    /// carrying the text where a glyph's face isn't valid, or <see cref="ModelingDiagnostics.TextFailed"/>, also where there is no
    /// file at <see cref="ModelTextOptions.FontPath"/> (decision 3683); a font replaced by
    /// Liberation Sans is a success with the warning <c>font.substituted</c>. A text carried by a failure (one whose face
    /// isn't valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Text&gt;</c> holds only a Text, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <param name="text">The text; line feeds break it into lines.</param>
    /// <param name="fontSize">The font's size: an em, in model units.</param>
    /// <param name="options">The font, its style, the alignments, a path to follow, the strokes' width and a rotation; null
    /// for the defaults (<see cref="ModelTextOptions.Default"/>).</param>
    /// <exception cref="ArgumentNullException"><paramref name="text"/> is null.</exception>
    /// <exception cref="ArgumentException"><see cref="ModelTextOptions.SingleLineWidth"/> isn't positive, or an alignment
    /// is for the other direction.</exception>
    public static Result<Text> Make(string text, double fontSize, ModelTextOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(text);
        // The warnings raised while it is made (font.substituted) on the result, as the constructor raises them
        return Failures.Try(() => new Text(text, fontSize, options));
    }

    /// <summary>
    /// Text of <paramref name="text"/> at <paramref name="fontSize"/> (the em's height in model units), in the font
    /// <paramref name="options"/> name, or read from their file.
    /// </summary>
    /// <param name="text">The text; line feeds break it into lines.</param>
    /// <param name="fontSize">The font's size: an em, in model units.</param>
    /// <param name="options">The font, its style, the alignments, a path to follow, the strokes' width and a rotation; null
    /// for the defaults (<see cref="ModelTextOptions.Default"/>).</param>
    /// <exception cref="ArgumentNullException"><paramref name="text"/> is null.</exception>
    /// <exception cref="ArgumentException"><see cref="ModelTextOptions.SingleLineWidth"/> isn't positive, or an alignment
    /// is for the other direction.</exception>
    /// <exception cref="ModelingException">
    /// The text can't be made: it is empty, a character has no glyph in the font (the message says which), the size isn't
    /// positive, there is no font file at the path or it can't be read, or a glyph's face isn't valid. The codes are the kernel's
    /// (<c>font.missing-glyph</c>, <c>font.malformed</c>…); <see cref="Make"/> gives the same as a result.
    /// </exception>
    public Text(string text, double fontSize, ModelTextOptions? options = null)
        : this(text, fontSize, options ?? ModelTextOptions.Default, 0)
    {
    }

    private Text(string text, double fontSize, ModelTextOptions options, int _)
        : this(new Deferred<Made>(() => BuildShape(text, fontSize, options)), text, fontSize, options)
    {
    }

    // The text made as the constructor's step (a font put in for one not installed is the object's warning), what it was
    // made with kept beside it
    private Text(Deferred<Made> making, string text, double fontSize, ModelTextOptions options)
        : base(() => making.Make().Shape, options.Rotation)
    {
        var made = making.Made;
        Content = text;
        FontSize = fontSize;
        // As used: the font found, its file, the strokes' width, the box's alignment on both axes; so the same options
        // make the same text again
        Options = options with
        {
            Font = made.Font,
            FontPath = made.FontPath,
            SingleLineWidth = made.SingleLineWidth,
            Align = options.Align is { } a ? TwoAxes(a) : null,
        };
    }

    /// <summary>The text.</summary>
    public string Content { get; }

    /// <summary>The font's size.</summary>
    public double FontSize { get; }

    /// <summary>
    /// The options the text was made with, as used: <see cref="ModelTextOptions.Font"/> is the family found, which may not
    /// be the one asked for, <see cref="ModelTextOptions.FontPath"/> its file (null for Kerf's own Liberation Sans), and
    /// <see cref="ModelTextOptions.SingleLineWidth"/> the strokes' width (build123d's resolved <c>font</c>,
    /// <c>font_path</c> and <c>single_line_width</c>). <c>new Text(t.Content, t.FontSize, t.Options)</c> makes the same
    /// text as built, before any move. The width is the one used, 4% of the size by default, so rebuilt at another size the
    /// strokes keep it: give <c>SingleLineWidth = null</c> for the new size's.
    /// </summary>
    public ModelTextOptions Options { get; }

    /// <summary>
    /// The path the text follows, where it is now: <see cref="ModelTextOptions.Path"/> turned by the text's
    /// <see cref="ModelTextOptions.Rotation"/> and moved, located and mirrored with it, as <see cref="Polygon.Points"/> are
    /// (decisions 3120, 3121); null for text not on a path. <see cref="Options"/> keeps the path as given, to make the
    /// same text again.
    /// </summary>
    public IShape1D? Path => Options.Path is { } path ? SinceBuiltCurve(path) : null;

    private readonly record struct Made(Shape Shape, string Font, string? FontPath, double SingleLineWidth);

    private static Made BuildShape(string txt, double fontSize, ModelTextOptions o)
    {
        LayerArgumentNullException.ThrowIfNull(txt);
        var (font, fontPath, style, align, path, positionOnPath, singleLineWidth) = (o.Font, o.FontPath, o.FontStyle, o.Align, o.Path, o.PositionOnPath, o.SingleLineWidth);
        var textAlign = (H: o.HorizontalAlignment, V: o.VerticalAlignment);
        double width = singleLineWidth ?? 0.04 * fontSize;
        if (singleLineWidth is { } w && !(w > 0.0))
            throw new LayerArgumentException($"single_line_width ({w}) must be greater than 0", nameof(ModelTextOptions.SingleLineWidth));
        if (textAlign.H is not (Kerf.Fonts.TextAlign.Left or Kerf.Fonts.TextAlign.Center or Kerf.Fonts.TextAlign.Right))
            throw new LayerArgumentException($"Horizontal TextAlign must be Left, Center, or Right. Got {textAlign.H}", nameof(ModelTextOptions.HorizontalAlignment));
        if (textAlign.V is not (Kerf.Fonts.TextAlign.Bottom or Kerf.Fonts.TextAlign.Center or Kerf.Fonts.TextAlign.Top or Kerf.Fonts.TextAlign.TopFirstLine))
            throw new LayerArgumentException($"Vertical TextAlign must be Bottom, Center, Top, or TopFirstLine. Got {textAlign.V}", nameof(ModelTextOptions.VerticalAlignment));

        // Past an end by no more than rounding, it is the end
        if (positionOnPath is < 0 and >= -Checks.Hair or > 1 and <= 1 + Checks.Hair)
            positionOnPath = Math.Round(positionOnPath);
        if (path is not null && !(positionOnPath >= 0 && positionOnPath <= 1))
            throw new LayerArgumentOutOfRangeException(nameof(ModelTextOptions.PositionOnPath), positionOnPath,
                $"A text's position on its path must be from 0, the path's start, to 1, its end; it was {Formatting.Number(positionOnPath)}.");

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
        {
            WarnOffPath(text.Children, path, positionOnPath);
            text = TopoUtil.MakeCompoundOf([.. text.Children.Select(glyph => OnPath(glyph, path, positionOnPath))]);
        }
        if (singleStroke)
            text = Outlined(text, width);
        return new Made(text, resolved.FamilyName, entryPath, width);
    }

    // The font asked for: from the file, choosing the face by family (else the file's first), or installed; Liberation
    // Sans where it isn't, with the library's warning. Liberation Sans by name without a file is always Kerf's own copy, so
    // that default text is the same shape on every machine: installed copies differ by version (OPS-A review, N5)
    private static (Kerf.Fonts.Font Font, string? Path) Resolve(string family, string? fontPath, FontStyle style)
    {
        if (fontPath is null && string.Equals(family, FontLibrary.DefaultFamily, StringComparison.OrdinalIgnoreCase))
            return (FontLibrary.Default(style), null);
        FontLibrary library;
        string name = family;
        if (fontPath is not null)
        {
            if (!File.Exists(fontPath))
                // What is on the disk isn't misuse: a failure, which Make gives as its result (decision 3683)
                throw Failures.Expected(ModelingDiagnostics.TextFailed, $"There is no font file at {fontPath}.", [],
                                        new FileNotFoundException($"No font file at {fontPath}", fontPath));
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

    // A letter whose middle lies past an end of an open path is set on the path's tangent there, off it: said (decision 87611)
    private static void WarnOffPath(IEnumerable<Shape> glyphs, IShape1D path, double position)
    {
        if (TopoUtil.AsWire(path).IsClosed)
            return;
        var length = path.Length;
        double before = 0, after = 0;
        int off = 0, all = 0;
        foreach (var glyph in glyphs)
        {
            var box = glyph.BoxWithWarnings();
            var along = position * length + (box.Minimum.X + box.Maximum.X) / 2;
            all++;
            if (along >= -Constants.Tolerance && along <= length + Constants.Tolerance)
                continue;
            off++;
            (before, after) = (Math.Max(before, -along), Math.Max(after, along - length));
        }
        if (off == 0)
            return;
        var past = new List<string>();
        if (before > 0)
            past.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{before:G4} before its start"));
        if (after > 0)
            past.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{after:G4} after its end"));
        WarningLog.Raise(ModelingDiagnostics.TextFailed,
            $"{off} of the text's {all} letters lie off its path, the furthest {string.Join(" and ", past)}: it runs on straight there. Give another PositionOnPath or HorizontalAlignment (Center, the default, puts half the text before the position), a smaller text or a longer path.");
    }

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

/// <summary>How <see cref="Text"/> is made: the font, its style, the alignments, a path to follow, the strokes' width and a
/// rotation.</summary>
public sealed record ModelTextOptions
{
    /// <summary>The defaults: Liberation Sans, regular, centred both ways, not aligned, on no path, not rotated.</summary>
    public static ModelTextOptions Default { get; } = new();

    /// <summary>
    /// The font's family; with <see cref="FontPath"/>, which of the file's fonts, else its first. Liberation Sans by
    /// default, which Kerf carries, so it is never missing (decision 3109).
    /// </summary>
    /// <exception cref="ArgumentNullException">Set to null.</exception>
    public string Font
    {
        get;
        init => field = value ?? throw new LayerArgumentNullException(nameof(Font), "A font's family is needed: Liberation Sans is the default.");
    } = "Liberation Sans";

    /// <summary>A font file (<c>.ttf</c>, <c>.otf</c>, <c>.ttc</c>) to read the font from; null to find it installed.</summary>
    public string? FontPath { get; init; }

    /// <summary>The style.</summary>
    public FontStyle FontStyle { get; init; } = FontStyle.Regular;

    /// <summary>Across the text's insertion point: Left, Center or Right. Centred by default.</summary>
    public TextAlign HorizontalAlignment { get; init; } = TextAlign.Center;

    /// <summary>Up and down from the text's insertion point: Bottom, Center, Top or TopFirstLine. Centred by default.</summary>
    public TextAlign VerticalAlignment { get; init; } = TextAlign.Center;

    /// <summary>How to align the text's bounding box; by default it isn't.</summary>
    public Alignment? Align { get; init; }

    /// <summary>An edge or wire for the text to follow, as given: where the text was built. <see cref="Text.Path"/> is
    /// where it is now, turned by <see cref="Rotation"/> and moved with the text.</summary>
    public IShape1D? Path { get; init; }

    /// <summary>
    /// Where along <see cref="Path"/> the text's insertion point is, 0 to 1: its start with
    /// <see cref="HorizontalAlignment"/> Left, its middle with Center. Letters past either end of an open path run on
    /// straight, with a warning (<see cref="ModelingDiagnostics.TextFailed"/>).
    /// </summary>
    public double PositionOnPath { get; init; }

    /// <summary>The width of a single-stroke font's strokes; null for 4% of the size.</summary>
    public double? SingleLineWidth { get; init; }

    /// <summary>An angle to rotate the text about Z.</summary>
    public Angle Rotation { get; init; }
}
