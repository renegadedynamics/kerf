// Ported from build123d tests/test_build_sketch.py (test_text, test_text_resolved_font_attributes, test_text_singleline,
// test_text_exceptions) and test_direct_api/test_compound.py (test_make_text), then measured against build123d 0.13
// on native OCCT 8.0.1 (unit 13E): the numbers are build123d's Text with font_path the same Liberation Sans 2.1.5 file.
// Omitted:
// - The "singleline" alias: build123d bundles Relief SingleLine CAD; Kerf ships no single-stroke font, so a test font
//   of strokes stands in.
// - Compound.make_text's single_line_width=0 (the strokes as wires): Text refuses a width of 0, as build123d's does.
// - test_text_singleline's digits and test_text_singleline_wide: build123d 0.13's fuse of strokes into one face per glyph
//   (issue #1238) with Relief's glyphs.
using System.IO.Compression;
using Kerf.Fonts;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public sealed class TextTests : IDisposable
{
    private readonly string _folder = Path.Combine(Path.GetTempPath(), "kerf-text-" + Guid.NewGuid().ToString("N"));

    public TextTests()
    {
        Directory.CreateDirectory(_folder);
        // The default font's own file, so that an installed Liberation Sans of another version can't change the numbers
        using (Stream compressed = typeof(FontLibrary).Assembly.GetManifestResourceStream("Kerf.Fonts.LiberationSans-Regular.ttf.gz")!)
        using (var font = new GZipStream(compressed, CompressionMode.Decompress))
        using (var file = File.Create(Liberation))
            font.CopyTo(file);
        foreach (var name in new[] { "KerfTestStrokes.ttf", "KerfTestGlyf.ttf" })
        {
            using var resource = typeof(TextTests).Assembly.GetManifestResourceStream("Fonts." + name)!;
            using var file = File.Create(Path.Combine(_folder, name));
            resource.CopyTo(file);
        }
    }

    public void Dispose() => Directory.Delete(_folder, recursive: true);

    private string Liberation => Path.Combine(_folder, "LiberationSans-Regular.ttf");

    private string Strokes => Path.Combine(_folder, "KerfTestStrokes.ttf");

    private static void AssertBox(ModelShape shape, double xMin, double yMin, double xMax, double yMax)
    {
        var box = shape.Bounds().Value;
        Assert.Equal(xMin, box.Minimum.X, 1e-9);
        Assert.Equal(yMin, box.Minimum.Y, 1e-9);
        Assert.Equal(xMax, box.Maximum.X, 1e-9);
        Assert.Equal(yMax, box.Maximum.Y, 1e-9);
    }

    [Fact]
    public void Text()
    {
        var t = new Text("test", 2);
        Assert.Equal("test", t.Content);
        Assert.Equal(2, t.FontSize);
        // Liberation Sans by default, which Kerf carries, so it is never replaced with a warning, as Arial was where it
        // isn't installed (decision 3109); always Kerf's own copy, so no file, even where one is installed: installed
        // copies differ by version, and default text is the same shape on every machine (OPS-A review, N5)
        Assert.Equal("Liberation Sans", t.Options.Font);
        Assert.Null(t.Options.FontPath);
        Assert.Empty(t.Warnings);
        Assert.Equal(FontStyle.Regular, t.Options.FontStyle);
        Assert.Equal(TextAlign.Center, t.Options.HorizontalAlignment);
        Assert.Equal(TextAlign.Center, t.Options.VerticalAlignment);
        Assert.Null(t.Options.Align);
        Assert.Null(t.Options.Path);
        Assert.Equal(0, t.Options.PositionOnPath);
        Assert.Equal(0.04 * 2, t.Options.SingleLineWidth);
        Assert.Equal(0, t.Rotation.Degrees);
        Assert.Equal(4, t.Faces().Count);
        Assert.True(t.Faces()[0].NormalAt().IsNear(new Vector3D(0, 0, 1)));
    }

    [Fact]
    public void Text_resolved_font_attributes()
    {
        using var warnings = WarningLog.Open();
        var text = new Text("test", 2, new ModelTextOptions { Font = "__missing_build123d_font__" });
        Assert.Equal("Liberation Sans", text.Options.Font);
        Assert.Null(text.Options.FontPath);
        Assert.Contains("'__missing_build123d_font__' (regular) isn't installed: Liberation Sans", Assert.Single(warnings.Raised.Select(d => d.Message)), StringComparison.Ordinal);

        var made = Kerf.Modeling.Text.Make("test", 2, new ModelTextOptions { Font = "__missing_build123d_font__" });
        Assert.True(made.IsSuccess);
        Assert.Equal(FontDiagnostics.Substituted, Assert.Single(made.Diagnostics).Code);
        // The result and its text carry the same warning (decision 3032); a step inside another hands its warnings on to the
        // outer one, as the outer used what it made, so the scope holds the constructor's and Make's: alike, one warning met
        // twice (the owner's ruling on review 1's finding 8)
        Assert.Equal<Diagnostic>(made.Diagnostics, made.Value.Warnings);
        Assert.Equal(2, Assert.Single(warnings.Raised).Count);
    }

    [Fact]
    public void Text_exceptions()
    {
        KerfAssert.Throws<ArgumentException>(() => new Text("test", 2, new ModelTextOptions { HorizontalAlignment = TextAlign.Bottom, VerticalAlignment = TextAlign.Bottom }));
        KerfAssert.Throws<ArgumentException>(() => new Text("test", 2, new ModelTextOptions { HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Left }));
        // The refusal names the option (OPS-A review, N6)
        Assert.Equal("SingleLineWidth", KerfAssert.Throws<ArgumentException>(() => new Text("test", 10, new ModelTextOptions { SingleLineWidth = 0 })).ParamName);
        Assert.Equal("HorizontalAlignment", KerfAssert.Throws<ArgumentException>(() => new Text("test", 10, new ModelTextOptions { HorizontalAlignment = Kerf.Fonts.TextAlign.Top })).ParamName);
        KerfAssert.Throws<ArgumentNullException>(() => new Text(null!, 10));
        KerfAssert.Throws<ArgumentNullException>(() => Kerf.Modeling.Text.Make("x", 10, new ModelTextOptions { Font = null! }));
        Assert.Throws<FileNotFoundException>(() => new Text("test", 10, new ModelTextOptions { FontPath = Path.Combine(_folder, "missing.ttf") }));
    }

    [Fact]
    public void Make_text_along_an_arc()
    {
        var arc = new ThreePointArc(new Point3D(-50, 0, 0), new Point3D(0, 20, 0), new Point3D(50, 0, 0)).Edge;
        Assert.Equal(4, new Text("test", 10, new ModelTextOptions { Path = arc }).Faces().Count);
        Assert.Equal(4, new Text("test", 10, new ModelTextOptions { Align = new Alignment(Align.Maximum, Align.Maximum), Path = arc }).Faces().Count);
    }

    // Text.Path is where the glyphs are: turned with the text from the start (decision 3121) and moved with it (3120);
    // Options.Path stays the path as given
    [Fact]
    public void A_texts_path_is_where_its_glyphs_are()
    {
        var line = new Line(new Point3D(10, 0, 0), new Point3D(40, 6, 0));
        var straight = new Text("Kerf", 5, new ModelTextOptions { Path = line, PositionOnPath = 0.4 });
        Assert.Same(straight.Options.Path, straight.Path);
        Assert.Null(new Text("Kerf", 5).Path);

        var turned = new Text("Kerf", 5, new ModelTextOptions { Path = line, PositionOnPath = 0.4, Rotation = Angle.FromDegrees(25) });
        Assert.Same(line, turned.Options.Path);
        var moved = (Text)turned.Moved(Placement.Translation(3, -2, 5) * Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(35)));
        var texts = new[] { straight, turned, moved };
        var far = new List<string>();
        for (int i = 0; i < texts.Length; i++)
        {
            var path = texts[i].Path!.AsShape();
            far.AddRange(texts[i].Faces().Select((glyph, g) => (g, d: glyph.AsShape().DistanceTo(path))).Where(x => x.d > 0.5).Select(x => $"text {i} glyph {x.g}: {x.d}"));
        }
        Assert.Empty(far);
        // The path as given is far from the turned glyphs
        Assert.Contains(turned.Faces(), glyph => glyph.AsShape().DistanceTo(line.Shape) > 2);
    }

    [Fact]
    public void Text_is_build123ds()
    {
        var holes = new Text("B8%@&ABDOPQRabdegopq0469", 10, new ModelTextOptions { Font = "Liberation Sans", FontPath = Liberation });
        Assert.Equal(26, holes.Faces().Count);
        Assert.Equal(378.16643714904797, holes.Faces().Sum(f => f.Area), 1e-9);
        AssertBox(holes, -76.52587900625, -5.37841806875, 76.87255869375, 3.94287119375);
        Assert.Equal(Liberation, holes.Options.FontPath);

        var lines = new Text("Line one\nsecond line\n3", 10, new ModelTextOptions { FontPath = Liberation, HorizontalAlignment = TextAlign.Right, VerticalAlignment = TextAlign.Bottom });
        Assert.Equal(186.85000936190286, lines.Faces().Sum(f => f.Area), 1e-9);
        AssertBox(lines, -50.3125001, -0.09765635, -0.439453025, 30.244140625);

        var aligned = new Text("Aligned", 10, new ModelTextOptions { FontPath = Liberation, Align = new Alignment(Align.Minimum, Align.Minimum) });
        AssertBox(aligned, 0, 0, 32.6953127, 9.3212892625);
        Assert.Equal(new Alignment(Align.Minimum, Align.Minimum), aligned.Options.Align);

        var turned = new Text("Turned 30", 10, new ModelTextOptions { FontPath = Liberation, Rotation = Angle.FromDegrees(30) });
        Assert.Equal(90.36050041516623, turned.Faces().Sum(f => f.Area), 1e-9);
        AssertBox(turned, -21.17241431126888, -12.87044035966881, 19.965788348130456, 13.446437475734943);
    }

    [Fact]
    public void Text_follows_a_path_as_build123ds_does()
    {
        var line = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(100, 50, 0)).Value;
        var onLine = new Text("On a line", 10, new ModelTextOptions { FontPath = Liberation, HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Bottom, Path = line, PositionOnPath = 0.1 });
        Assert.Equal(8, onLine.Faces().Count);
        Assert.Equal(75.03941853841145, onLine.Faces().Sum(f => f.Area), 1e-9);
        AssertBox(onLine, 8.388979845592521, 6.212033271387832, 44.77069410349838, 26.77730574225979);
        Assert.Equal(0.1, onLine.Options.PositionOnPath);
        Assert.NotNull(onLine.Options.Path);

        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 40), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var onArc = new Text("Round the arc", 10, new ModelTextOptions { FontPath = Liberation, HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Bottom, Path = arc });
        Assert.Equal(11, onArc.Faces().Count);
        Assert.Equal(124.15964603424071, onArc.Faces().Sum(f => f.Area), 1e-9);
        AssertBox(onArc, 0.07856874846099454, 0.17722439826134712, 40.1014709234955, 40.03626127465843);
    }

    [Fact]
    public void A_character_of_several_faces_turns_as_one()
    {
        // build123d places each face of a character on its own (the dot of an i at its own centre's tangent); Kerf places
        // the character (decision 2024): the dots stay over their stems
        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.XY, 20), Angle.FromDegrees(0), Angle.FromDegrees(180)).Value).Value;
        var text = new Text("iiij%", 10, new ModelTextOptions { FontPath = Liberation, HorizontalAlignment = TextAlign.Left, VerticalAlignment = TextAlign.Bottom, Path = arc, PositionOnPath = 0.2 });
        Assert.Equal(11, text.Faces().Count);
        Assert.Equal(42.36591259638468, text.Faces().Sum(f => f.Area), 1e-9);
        var box = text.Bounds().Value;
        Assert.Equal(15.78193213263008, box.Maximum.X, 1e-9);
        Assert.Equal(20.05693017714964, box.Maximum.Y, 1e-6);   // build123d's 19.856, its dots turned apart
    }

    [Fact]
    public void Text_singleline()
    {
        const double fontSize = 10;
        var singleline = new Text("IL", fontSize, new ModelTextOptions { Font = "Kerf Test SingleLine", FontPath = Strokes });
        Assert.All(singleline.Faces(), f => Assert.True(f.IsValid));
        Assert.Equal(fontSize * 0.04, singleline.Options.SingleLineWidth);
        Assert.Equal("modeling.text-failed", ModelingDiagnostics.TextFailed.Value);
        // Each stroke outlined to the width all round: I one stadium, L two fused at the corner
        Assert.Equal(2, singleline.Faces().Count);
        double r = 0.2;
        Assert.Equal(7 * 0.4 + Math.PI * r * r, singleline.Faces().OrderBy(f => f.Area).First().Area, 1e-6);

        var wider = new Text("IL", fontSize, new ModelTextOptions { Font = "Kerf Test SingleLine", FontPath = Strokes, SingleLineWidth = 1 });
        Assert.Equal(1, wider.Options.SingleLineWidth);
        Assert.True(wider.Faces().Sum(f => f.Area) > singleline.Faces().Sum(f => f.Area));
    }

    [Fact]
    public void A_style_the_font_hasnt_is_slanted_with_a_warning()
    {
        string glyf = Path.Combine(_folder, "KerfTestGlyf.ttf");
        var upright = new Text("o", 10, new ModelTextOptions { Font = "Kerf Test Glyf", FontPath = glyf });
        using var warnings = WarningLog.Open();
        var italic = new Text("o", 10, new ModelTextOptions { Font = "Kerf Test Glyf", FontPath = glyf, FontStyle = FontStyle.Italic });
        Assert.Equal(upright.Faces().Sum(f => f.Area), italic.Faces().Sum(f => f.Area), 1e-9); // a shear: OCCT's is 3% smaller
        Assert.True(italic.Bounds().Value.Maximum.X > upright.Bounds().Value.Maximum.X);
        Assert.Contains("no italic style", Assert.Single(warnings.Raised.Select(d => d.Message)), StringComparison.Ordinal);
        Assert.Equal(FontStyle.Italic, italic.Options.FontStyle);
        // A family the file hasn't is its first font, as build123d chooses
        Assert.Equal("Kerf Test Glyf", new Text("o", 10, new ModelTextOptions { Font = "Another", FontPath = glyf }).Options.Font);
    }

    [Fact]
    public void Text_that_cant_be_made_fails_saying_why()
    {
        // build123d draws the font's missing-glyph box, draws nothing for an empty text, and crashes at size 0
        var missing = Kerf.Modeling.Text.Make("Rate 中", 10, new ModelTextOptions { FontPath = Liberation });
        Assert.Equal(FontDiagnostics.MissingGlyph, missing.Error!.Code);
        Assert.Contains("'中' (U+4E2D)", missing.Error.Message, StringComparison.Ordinal);
        var thrown = Assert.Throws<ModelingException>(() => new Text("Rate 中", 10, new ModelTextOptions { FontPath = Liberation }));
        Assert.Contains("U+4E2D", thrown.Message, StringComparison.Ordinal);

        Assert.Equal(FontDiagnostics.TextEmpty, Kerf.Modeling.Text.Make("", 10).Error!.Code);
        Assert.Equal(DiagnosticCode.InvalidInput, Kerf.Modeling.Text.Make("x", 0).Error!.Code);

        File.WriteAllText(Path.Combine(_folder, "broken.ttf"), "This is not a font file, only text.");
        Assert.Equal(FontDiagnostics.Unsupported, Kerf.Modeling.Text.Make("x", 10, new ModelTextOptions { FontPath = Path.Combine(_folder, "broken.ttf") }).Error!.Code);
    }

    [Fact]
    public void Text_embossed_and_engraved()
    {
        var plate = new Box(60, 20, 4);
        var label = new Text("KERF", 8, new ModelTextOptions { FontPath = Liberation }).Moved(Placement.At(new Point3D(0, 0, 2)));
        double area = label.Faces().Sum(f => f.Area);
        Part embossed = plate + Extrude(label, 1).Value;
        Part engraved = plate - Extrude(label, -1).Value;
        Assert.Equal(60 * 20 * 4 + area, embossed.Volume, 1e-6);
        Assert.Equal(60 * 20 * 4 - area, engraved.Volume, 1e-6);
        Assert.True(embossed.IsValid && engraved.IsValid);
    }

    // OPS-A (decision 3109): Text's optional parameters are a ModelTextOptions, kept as used on Text.Options

    [Fact]
    public void Text_by_default_is_Liberation_Sans_the_same_as_asked_for_by_name()
    {
        var byDefault = new Text("Kerf 0.11", 10);
        var named = new Text("Kerf 0.11", 10, new ModelTextOptions { Font = "Liberation Sans" });
        Assert.Empty(byDefault.Warnings);
        Assert.Equal(named.Options, byDefault.Options);
        Assert.Equal(named.Faces().Count, byDefault.Faces().Count);
        Assert.Equal(named.Area, byDefault.Area, 12);
        Assert.Equal(ModelTextOptions.Default, new ModelTextOptions());
        Assert.Equal("Liberation Sans", ModelTextOptions.Default.Font);
        KerfAssert.Throws<ArgumentNullException>(() => new ModelTextOptions { Font = null! });
    }

    [Fact]
    public void Each_option_reaches_the_text_and_its_options_as_used()
    {
        var arc = new ThreePointArc(new Point3D(-80, 0, 0), new Point3D(0, 80, 0), new Point3D(80, 0, 0)).Edge;
        var asked = new ModelTextOptions
        {
            Font = "Liberation Sans",
            FontPath = Liberation,
            FontStyle = FontStyle.Bold,
            HorizontalAlignment = TextAlign.Left,
            VerticalAlignment = TextAlign.Bottom,
            Align = Align.Minimum,
            Path = arc,
            PositionOnPath = 0.25,
            SingleLineWidth = 0.7,
            Rotation = Angle.FromDegrees(15),
        };
        var t = new Text("Each", 10, asked);
        Assert.Equal("Liberation Sans", t.Options.Font);
        Assert.Equal(Liberation, t.Options.FontPath);
        Assert.Equal(FontStyle.Bold, t.Options.FontStyle);
        Assert.Equal(TextAlign.Left, t.Options.HorizontalAlignment);
        Assert.Equal(TextAlign.Bottom, t.Options.VerticalAlignment);
        // The box's alignment on both axes, as it was used
        Assert.Equal(new Alignment(Align.Minimum, Align.Minimum), t.Options.Align);
        Assert.Equal<IShape1D?>(arc, t.Options.Path);
        Assert.Equal(0.25, t.Options.PositionOnPath);
        Assert.Equal(0.7, t.Options.SingleLineWidth);
        Assert.Equal(15, t.Options.Rotation.Degrees, 12);
        Assert.Equal(15, t.Rotation.Degrees, 12);
        // A bold asked of a file of the regular style only: the regular, with the warning that says so
        Assert.Contains(t.Warnings, d => d.Code == FontDiagnostics.Substituted);
    }

    [Fact]
    public void Text_made_again_from_its_options_is_the_same_text()
    {
        var line = new Line(new Point3D(-40, -5, 0), new Point3D(40, 5, 0));
        foreach (var options in new ModelTextOptions?[]
        {
            null,
            new() { Font = "__missing_build123d_font__" },
            new() { FontPath = Liberation, HorizontalAlignment = TextAlign.Right, VerticalAlignment = TextAlign.TopFirstLine, Rotation = Angle.FromDegrees(30) },
            new() { FontPath = Liberation, Align = Align.Maximum, Path = line, PositionOnPath = 0.1 },
            new() { Font = "Kerf Test SingleLine", FontPath = Strokes },
        })
        {
            var t = new Text(options?.Font == "Kerf Test SingleLine" ? "IL" : "Again 8", 10, options);
            var again = new Text(t.Content, t.FontSize, t.Options);
            Assert.Equal(t.Options, again.Options);
            Assert.Equal(t.Faces().Count, again.Faces().Count);
            Assert.Equal(t.Area, again.Area, 12);
            var (box, boxAgain) = (t.Bounds().Value, again.Bounds().Value);
            Assert.Equal(box.Minimum, boxAgain.Minimum);
            Assert.Equal(box.Maximum, boxAgain.Maximum);
        }
    }
}
