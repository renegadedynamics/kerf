using System.Globalization;

namespace Kerf.Modeling;

// A Curvature end's tangent shortened where its default length carries the loft past its sections (decision 90361)
internal static partial class ControlledLoft
{
    // How many shortened builds a loft that strays from a long curvature end tries, at most
    private const int MostShortenings = 4;

    // Past this share of its largest section's size a loft strays so far from its sections that, where shortening its
    // curvature end brings it closer, no try keeping within SmoothOvershoot refuses it (decision 90361)
    private const double GrossOvershoot = 1;

    // Set while a loft is built with its curvature ends shortened, so that build doesn't shorten in turn (decision 90361)
    private static readonly AsyncLocal<bool> Shortening = new();

    /// <summary>
    /// A loft built again with its curvature ends shortened (decision 90361): its result, and the warnings it raised,
    /// which are the step's in place of those of the build it replaces.
    /// </summary>
    private sealed class Shortened((ModelShape Made, LoftReport Report) built, IReadOnlyList<Diagnostic> warnings) : Exception
    {
        public (ModelShape Made, LoftReport Report) Built { get; } = built;
        public IReadOnlyList<Diagnostic> Warnings { get; } = warnings;
    }

    /// <summary>
    /// Where the loft strays past its sections by more than a Smooth loft's share (5e-2 of its largest section's size) in
    /// the end span of a Curvature end of the default weight, that end's tangent is shortened (its weight scaled by a
    /// factor, the second-derivative row refitted to the faces for it, decision 89703), the loft built again, until it keeps
    /// within the share (decision 90361). G2 needs κ = |C'×C''|/|C'|³, so a shorter tangent meets the same curvature with a
    /// smaller C'' (as its square), and the bend stays near the section. Returns null where nothing is to be done, or where
    /// the first shortened build comes no closer (the end's length isn't what carries the loft past: the loft built stands,
    /// warned of as before); throws <see cref="Shortened"/> with the first shortened build that keeps within; and refuses
    /// with <c>loft-overshoot</c> where shortening brings it closer but none tried keeps within, or a shorter one isn't built.
    /// </summary>
    private static void Shorten(LoftReport.OvershootReport overshoot, int k, IReadOnlyList<Shape> given, ModelLoftOptions options, bool surface,
                                IReadOnlyList<IShape>? objects, ProofClock? clock, Column[] columns, IReadOnlyList<Section> sections)
    {
        if (Shortening.Value || Hinting.Value || !(overshoot.Largest > SmoothOvershoot))
            return;
        static bool Long(SectionCondition end) => end is SectionCondition.Curvature { Weight: 1 };
        var atStart = overshoot.Span == 0 && Long(options.Start);
        var atEnd = overshoot.Span == k - 2 && Long(options.End);
        if (!atStart && !atEnd)
            return;
        ModelLoftOptions Scaled(double f) => options with
        {
            Start = atStart ? ((SectionCondition.Curvature)options.Start) with { Weight = f } : options.Start,
            End = atEnd ? ((SectionCondition.Curvature)options.End) with { Weight = f } : options.End,
        };
        // A balloon's bend (past its size) goes as the factor's square: each try aims at a quarter of the share by that,
        // and at least halves the factor. Under its size the bend is the faces' and sections' together and goes more
        // nearly as the factor itself (the balloon at w = 1: 0.125, 0.080 and 0.045 at 1, a half and a quarter), and only
        // one try is made, so it aims at a quarter by that. Rounded down to three figures so the weight reads plainly
        static double Step(double largest) => Math.Min(0.5, Math.Sqrt(0.25 * SmoothOvershoot / largest));
        var f = Down(overshoot.Largest > GrossOvershoot ? Step(overshoot.Largest) : Math.Min(0.5, 0.25 * SmoothOvershoot / overshoot.Largest));
        var before = overshoot.Largest;
        var tried = f;
        string? refused = null;
        for (int i = 0; i < MostShortenings; i++)
        {
            tried = f;
            (ModelShape Made, LoftReport Report) built;
            IReadOnlyList<Diagnostic> warnings;
            // A try's warnings are the step's only where it is kept, raised again in place of the loft it replaces
            using (var trying = WarningLog.Trying())
            {
                try
                {
                    Shortening.Value = true;
                    built = Run(given, Scaled(f), surface, objects, clock);
                    warnings = trying.Raised;
                }
                catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
                {
                    if (i == 0)
                        return;
                    refused = e is ModelingException m ? m.Error.Message : e.Message;
                    break;
                }
                finally
                {
                    Shortening.Value = false;
                }
            }
            var largest = built.Report.Overshoot.Largest;
            if (largest <= SmoothOvershoot)
            {
                // The report gives the condition asked, and the weight the end was built with
                var report = built.Report with
                {
                    Start = atStart && built.Report.Start is { } start ? start with { Requested = options.Start } : built.Report.Start,
                    End = atEnd && built.Report.End is { } end ? end with { Requested = options.End } : built.Report.End,
                };
                throw new Shortened((built.Made, report), warnings);
            }
            // The first try no closer by a tenth: the length isn't the cause, and the loft built stands. Nor where the loft
            // strays less than its own size and the first try doesn't keep within: a bend that size is the sections' and
            // faces' together (a dome to a smaller circle, 0.14 to 0.35), not a balloon, and it builds, warned of, as it did
            if (i == 0 && (!(largest < 0.9 * before) || !(overshoot.Largest > GrossOvershoot)))
                return;
            before = largest;
            f = Down(f * Step(largest));
        }
        throw TooSharp(overshoot, before, tried, refused, atStart, atEnd, k, options, columns, sections);
    }

    /// <summary>The refusal of a curvature end no shortening keeps near its sections (decision 90361), naming what it needs.</summary>
    private static ModelingException TooSharp(LoftReport.OvershootReport overshoot, double shortest, double f, string? refused, bool atStart, bool atEnd, int k,
                                              ModelLoftOptions options, Column[] columns, IReadOnlyList<Section> sections)
    {
        var ends = new List<string>();
        var needed = 0.0;
        var shapes = new List<Shape>();
        foreach (var (asked, start) in new[] { (atStart, true), (atEnd, false) })
        {
            if (!asked)
                continue;
            // With rails the columns aren't the surface made (it is swung through the rails' maps after), so no figure
            var curvature = options.Rails.IsDefaultOrEmpty ? Needed(columns, start) : double.NaN;
            if (double.IsFinite(curvature))
                needed = Math.Max(needed, curvature);
            var faces = ((SectionCondition.Curvature)(start ? options.Start : options.End)).Faces;
            var needs = double.IsFinite(curvature) && curvature > 0
                ? string.Create(CultureInfo.InvariantCulture, $", which needs a curvature up to {curvature:G3} /mm across the section (a radius of {1 / curvature:G3} mm)")
                : "";
            ends.Add(string.Create(CultureInfo.InvariantCulture,
                $"the {(start ? "start" : "end")} (section {(start ? 1 : k)}) on {(faces.Length == 1 ? "its face" : $"its {faces.Length} faces")}{needs}"));
            shapes.Add(start ? sections[0].Given : sections[^1].Given);
            shapes.AddRange(faces.Select(x => (Shape)x));
        }
        var at = overshoot.At;
        var tried = refused is null
            ? string.Create(CultureInfo.InvariantCulture, $"shortened to {f:G3} of its length it still strays {shortest:G3}")
            : string.Create(CultureInfo.InvariantCulture, $"shortened further it isn't built: {refused}");
        return Refusal(ModelingDiagnostics.LoftOvershoot, string.Create(CultureInfo.InvariantCulture,
            $"The curvature end at {string.Join(" and ", ends)} carries the loft far past its sections: with the tangent's default length it strays {overshoot.Largest:G3} of its largest section's size, near ({at.X:G6}, {at.Y:G6}, {at.Z:G6}), and {tried}, past {SmoothOvershoot:G1}. The faces bend too sharply at the section for the loft to follow them and stay near its sections. Start the loft where the faces bend less, ask a Tangent end, or give the end a weight of its own (its bend then is the weight's, warned of where it strays)."),
            [("largest", overshoot.Largest), ("shortest", shortest), ("factor", f), ("curvature", needed), ("threshold", SmoothOvershoot), ("x", at.X), ("y", at.Y), ("z", at.Z)],
            [.. shapes]);
    }

    /// <summary>
    /// The largest curvature the loft takes across its first (or last) section, |S_v × S_vv| / |S_v|³ at nine points across
    /// each column there: the faces' curvature across the section, which a Curvature end meets.
    /// </summary>
    private static double Needed(Column[] columns, bool start)
    {
        var most = 0.0;
        foreach (var column in columns)
        {
            var surface = SurfaceOf(column.Grid, column.Basis, column.VBasis);
            var (u0, u1) = (column.Basis.Knots[0], column.Basis.Knots[^1]);
            var v = start ? column.VBasis.Knots[0] : column.VBasis.Knots[^1];
            for (int i = 0; i <= 8; i++)
            {
                var d = surface.Derivatives(u0 + (u1 - u0) * i / 8, v, 2);
                var speed = d.DerivativeV.Magnitude;
                if (speed > 0)
                    most = Math.Max(most, d.DerivativeV.Cross(d.DerivativeVV).Magnitude / (speed * speed * speed));
            }
        }
        return most;
    }
}
