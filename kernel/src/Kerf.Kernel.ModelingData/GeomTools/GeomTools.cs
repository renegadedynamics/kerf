// Port of: src/ModelingData/TKGeomBase/GeomTools/GeomTools.hxx
// Port of: src/ModelingData/TKGeomBase/GeomTools/GeomTools.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Geometry;

namespace Kerf.Engine.Exchange.Brep;

/// <summary>
/// Writing and reading curves and surfaces in OCCT's text format (the geometry of a <c>.brep</c> file), and dumping
/// them readably. The sets (<see cref="SurfaceSet"/>, <see cref="CurveSet"/>,
/// <see cref="Curve2dSet"/>) write and read whole tables.
/// </summary>
/// <remarks>
/// OCCT's streams are a <see cref="TextWriter"/> and a <see cref="TextReader"/>, with C++'s stream state kept by
/// <see cref="StreamUtilities"/>: <see cref="Write(Curve3D, TextWriter)"/> writes reals at the writer's precision
/// (6 significant digits unless <see cref="StreamUtilities.Precision(TextWriter, int)"/> sets another, as C++'s
/// <c>OS.precision(n)</c>); the sets' <c>Write</c> methods use 17. OCCT's debugger helper <c>GeomTools_Dump(void*)</c>
/// (GeomTools_Debug.cxx) is not ported.
/// </remarks>
internal static class GeomTools
{
    // OCCT's global handler: a setting of the operation context (unit 10I), by default one that raises on any type
    internal static readonly ContextKey<UndefinedTypeHandler> HandlerSetting = new("GeomTools.UndefinedTypeHandler", new());

    /// <summary>Writes a readable dump of the surface.</summary>
    public static void Dump(Surface s, TextWriter os)
    {
        SurfaceSet.PrintSurface(s, os);
    }

    /// <summary>Writes the surface in the compact (file) format.</summary>
    public static void Write(Surface s, TextWriter os)
    {
        SurfaceSet.PrintSurface(s, os, true);
    }

    /// <summary>Reads a surface written by <see cref="Write(Surface, TextWriter)"/>; null if it can't be built.</summary>
    public static void Read(out Surface? s, TextReader IS)
    {
        s = SurfaceSet.ReadSurface(IS);
    }

    /// <summary>Writes a readable dump of the curve.</summary>
    public static void Dump(Curve3D c, TextWriter os)
    {
        CurveSet.PrintCurve(c, os);
    }

    /// <summary>Writes the curve in the compact (file) format.</summary>
    public static void Write(Curve3D c, TextWriter os)
    {
        CurveSet.PrintCurve(c, os, true);
    }

    /// <summary>Reads a curve written by <see cref="Write(Curve3D, TextWriter)"/>; null if it can't be built.</summary>
    public static void Read(out Curve3D? c, TextReader IS)
    {
        c = CurveSet.ReadCurve(IS);
    }

    /// <summary>Writes a readable dump of the 2D curve.</summary>
    public static void Dump(Curve2D c, TextWriter os)
    {
        Curve2dSet.PrintCurve2d(c, os);
    }

    /// <summary>Writes the 2D curve in the compact (file) format.</summary>
    public static void Write(Curve2D c, TextWriter os)
    {
        Curve2dSet.PrintCurve2d(c, os, true);
    }

    /// <summary>Reads a 2D curve written by <see cref="Write(Curve2D, TextWriter)"/>; null if it can't be built.</summary>
    public static void Read(out Curve2D? c, TextReader IS)
    {
        c = Curve2dSet.ReadCurve2d(IS);
    }

    /// <summary>
    /// Installs the handler of the curve and surface types GeomTools doesn't know, for the rest of the current flow of
    /// execution (<see cref="OperationContext"/>; OCCT's handler is a global). A null handler is ignored.
    /// </summary>
    public static void SetUndefinedTypeHandler(UndefinedTypeHandler? aHandler)
    {
        if (aHandler is not null)
        {
            OperationContext.Set(HandlerSetting, aHandler);
        }
    }

    /// <summary>The handler of the curve and surface types GeomTools doesn't know.</summary>
    public static UndefinedTypeHandler GetUndefinedTypeHandler() => HandlerSetting.Value;

    /// <summary>
    /// The deepest nesting of trimmed, offset and swept geometry the readers accept (a trimmed curve of a line is 2):
    /// reading recurses once per level.
    /// </summary>
    public const int MaxGeometryNesting = 64;

    [ThreadStatic]
    private static int s_nesting;

    /// <summary>
    /// Enters one level of nested geometry, for the readers; disposing the result leaves it.
    /// </summary>
    /// <exception cref="StreamFormatErrorException">The geometry is nested more than <see cref="MaxGeometryNesting"/>
    /// deep.</exception>
    internal static NestingLevel Nesting()
    {
        // Kerf: untrusted input
        if (s_nesting >= MaxGeometryNesting)
        {
            throw new StreamFormatErrorException("GeomTools: geometry nested more than " + MaxGeometryNesting + " deep");
        }

        s_nesting++;
        return new NestingLevel();
    }

    internal readonly ref struct NestingLevel
    {
        public void Dispose() => s_nesting--;
    }

    /// <summary>
    /// The longest word <see cref="GetReal"/> reads as a number (decision 5704): a double has at most 767 significant
    /// digits, and no writer pads one to this length; a longer word is refused rather than read into memory whole.
    /// </summary>
    public const int MaxRealLength = 4096;

    /// <summary>
    /// Reads a real: the next word, whole, up to <see cref="MaxRealLength"/> characters, converted with
    /// <see cref="StreamUtilities.Strtod(string)"/>.
    /// 0 at the end of the text or where there is no word.
    /// </summary>
    /// <exception cref="StreamFormatErrorException">The word isn't wholly a finite number, or is longer than
    /// <see cref="MaxRealLength"/>.</exception>
    /// <remarks>
    /// OCCT 8.0.1 reads at most 30 characters, so that a longer number (another writer's, with more digits than a double
    /// holds) was read as two, and every field after it shifted: the read failed, or read other data. Upstream
    /// (d9518ceb77, OCCT 8.0.2) reads up to 511 and fails the stream past that; Kerf reads the word whole up to
    /// <see cref="MaxRealLength"/> characters and refuses a longer one, so that the cost of one word stays small whatever
    /// the data's size. A word that isn't wholly a number is refused (OCCT takes its longest numeric prefix, 0 where it has
    /// none, without a word): read whole, a word past 30 characters that held no number would otherwise read as 0 where
    /// OCCT's split failed the read.
    /// </remarks>
    public static void GetReal(TextReader IS, out double value)
    {
        value = 0.0;
        if (StreamUtilities.Eof(IS))
        {
            return;
        }

        // Kerf: at most MaxRealLength characters and one more read, so that a longer word is refused unread (decision 5704)
        string buffer = StreamUtilities.ReadWord(IS, MaxRealLength + 2) ?? "";
        string shown = buffer.Length > 40 ? buffer[..40] + "..." : buffer;
        if (buffer.Length > MaxRealLength)
        {
            throw new StreamFormatErrorException(FormattableString.Invariant($"A number in the file is longer than {MaxRealLength} characters: {shown}"));
        }
        value = StreamUtilities.Strtod(buffer, out int end);
        // Kerf: a word that isn't wholly a number is no real (decision 5704)
        if (end != buffer.Length)
        {
            throw new StreamFormatErrorException($"A number in the file isn't one: {shown}");
        }
        // Kerf: no geometry has these, and an infinite radius or range hangs what's done with it (decision 1914)
        if (!double.IsFinite(value))
        {
            throw new StreamFormatErrorException($"A number in the file isn't finite: {shown}");
        }
    }
}
