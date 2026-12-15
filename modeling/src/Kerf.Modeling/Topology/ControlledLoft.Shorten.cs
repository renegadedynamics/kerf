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
        // Only a balloon: past the loft's own size (option C of round 2). Under it no new code runs, and the loft is the
        // same to the bit, warned of as before
        if (Shortening.Value || Hinting.Value || !(overshoot.Largest > GrossOvershoot))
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
        // and at least halves the factor. Rounded down to three figures so the weight reads plainly
        static double Step(double largest) => Math.Min(0.5, Math.Sqrt(0.25 * SmoothOvershoot / largest));
        var f = Down(Step(overshoot.Largest));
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
                // Its proof is not taken on trust (round 2's Task A: a short tangent leaves a small second derivative, and the
                // poles' rounding against it was found past the Taylor-model bound with Proved = true): the built surface is
                // measured independently at the section, and a try that measures past its bound is refused, never returned
                foreach (var (asked, first) in new[] { (atStart, true), (atEnd, false) })
                    if (asked && CurvatureUnconfirmed(built.Made, first ? built.Report.Start : built.Report.End, first ? options.Start : options.End,
                            first ? sections[0] : sections[^1]) is { } off)
                        throw ShortenedUnconfirmed(off, first, f, overshoot, first ? sections[0] : sections[^1], (SectionCondition.Curvature)(first ? options.Start : options.End));
                throw new Shortened((built.Made, report), warnings);
            }
            // The first try no closer by a tenth: the length isn't the cause, and the loft built stands, after one extra build
            if (i == 0 && !(largest < 0.9 * before))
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
    /// <summary>
    /// A Curvature end measured independently of its proof (decision 90361; written for shortened ends, and meant for any
    /// end whose proof is in doubt: lane FG's explicit weights): at 200 points of each edge of the
    /// section, the built shape's own faces (their stored surfaces, evaluated by their own derivatives at each point's foot)
    /// against the faces asked (<see cref="FormOf"/>), compared as the search compares them (<see cref="Compared"/>). Null
    /// where every point measured keeps within the end's reported bound (the proof's, or the search's where larger) and
    /// the measure's own rounding allowance; else the worst, that bound with its allowance, and where. A section no point
    /// of which could be measured is unconfirmed too (worst infinite).
    /// </summary>
    private static (double Worst, double Allowed, Point3D At)? CurvatureUnconfirmed(ModelShape made, LoftReport.EndReport? end, SectionCondition asked, Section section)
    {
        if (end is null || asked is not SectionCondition.Curvature curvature)
            return null;
        var bound = Math.Max(end.CurvatureFromRequestedBound ?? 0, end.CurvatureFromRequested ?? 0);
        var cache = new FaceCache();
        var hold = 1e-6 * Math.Max(1, section.Size);
        var sides = made.Faces().Where(f => !cache.Surface(f).TryGetPlane(out _)).ToList();
        double worst = 0, allowance = 0;
        var at = section.Centroid;
        var measured = 0;
        const int points = 200;
        foreach (var edge in section.Given.Edges())
            for (int i = 0; i <= points; i++)
            {
                var p = edge.PositionAt(i / (double)points);
                var tangent = edge.TangentAt(i / (double)points);
                foreach (var side in sides)
                {
                    var (normal, gap, uv) = FaceNormal(side, p, cache, hold);
                    if (!(gap < hold) || uv is not { } where)
                        continue;
                    // On the end edge itself: the foot lands up to about 1e-9 in the across parameter inside the face, and
                    // with a short tangent the across curvature changes as about 1/w³ per unit from the edge, so a foot
                    // off it reads real off-edge geometry, not the end's (lane FG's exact referee). A parameter within
                    // 1e-6 of its range of a bound of the face's domain is taken onto that bound (FG's rule)
                    var (ub, vb) = cache.UvBounds(side);
                    var d = cache.Surface(side).Derivatives(OntoBound(where.U, ub), OntoBound(where.V, vb), 2);
                    var n = d.DerivativeU.Cross(d.DerivativeV);
                    if (!(n.Magnitude > 0))
                        continue;
                    n = n.Normalized();
                    var along = tangent - n * tangent.Dot(n);
                    if (!(along.Magnitude > 0.5 * tangent.Magnitude))
                        continue;
                    var loft = new Form(n, d.DerivativeU, d.DerivativeV, d.DerivativeUU.Dot(n), d.DerivativeUV.Dot(n), d.DerivativeVV.Dot(n));
                    var face = Across(section, curvature.Faces, d.Point, along, null, cache).Face;
                    var compared = Compared(loft, FormOf(face, d.Point, section, cache), along, section.Size);
                    // The measure's rounding: a few hundred units in the last place of the derivatives' full size over the
                    // metric (the loft's and the face's), and of the coordinates' size over the section's squared
                    var faceForm = FormOf(face, d.Point, section, cache);
                    var principal = Math.Max(Math.Max(Math.Abs(faceForm.Of(along.Normalized(), along.Normalized())), Math.Abs(faceForm.Of(n.Cross(along).Normalized(), n.Cross(along).Normalized()))), 1 / section.Size);
                    var metric = Math.Min(d.DerivativeU.Dot(d.DerivativeU), d.DerivativeV.Dot(d.DerivativeV));
                    var sizes = (d.DerivativeUU.Magnitude + 2 * d.DerivativeUV.Magnitude + d.DerivativeVV.Magnitude) / Math.Max(metric, double.Epsilon)
                        + 4 * (new Vector3D(p.X, p.Y, p.Z).Magnitude + section.Size) / (section.Size * section.Size);
                    allowance = Math.Max(allowance, 256 * 1.1102230246251565e-16 * sizes / principal);
                    measured++;
                    var value = double.IsFinite(compared.Worst) ? compared.Worst : double.PositiveInfinity;
                    if (!(value <= worst))
                        (worst, at) = (value, d.Point);
                }
            }
        if (measured == 0)
            return (double.PositiveInfinity, bound, section.Centroid);
        return worst <= bound + allowance ? null : (worst, bound + allowance, at);
    }

    /// <summary>A parameter within 1e-6 of its range of either end of a face's domain, taken onto that end (lane FG's rule).</summary>
    private static double OntoBound(double t, Interval range)
    {
        var near = 1e-6 * (range.Maximum - range.Minimum);
        return Math.Abs(t - range.Minimum) <= near ? range.Minimum : Math.Abs(t - range.Maximum) <= near ? range.Maximum : t;
    }

    /// <summary>The refusal of a shortened Curvature end its independent measure doesn't confirm (decision 90361).</summary>
    private static ModelingException ShortenedUnconfirmed((double Worst, double Allowed, Point3D At) off, bool start, double f, LoftReport.OvershootReport overshoot,
                                                 Section section, SectionCondition.Curvature asked) =>
        Refusal(ModelingDiagnostics.LoftNotProved, string.Create(CultureInfo.InvariantCulture,
            $"The curvature end at the {(start ? "start" : "end")} carries the loft far past its sections with the tangent's default length (it strays {overshoot.Largest:G3} of its largest section's size), and shortened to {f:G3} of its length it can't be shown to bend as its faces: measured on the surface built, its curvature near ({off.At.X:G6}, {off.At.Y:G6}, {off.At.Z:G6}) differs from theirs by {off.Worst:G3} of theirs, past the {off.Allowed:G3} its proof gives. The faces bend too sharply at the section for the loft to follow them and stay near its sections. Start the loft where the faces bend less, ask a Tangent end, or give the end a weight of its own (its bend then is the weight's, warned of where it strays)."),
            [("largest", overshoot.Largest), ("factor", f), ("measured", off.Worst), ("allowed", off.Allowed), ("x", off.At.X), ("y", off.At.Y), ("z", off.At.Z)],
            [section.Given, .. asked.Faces.Select(x => (Shape)x)]);
}
