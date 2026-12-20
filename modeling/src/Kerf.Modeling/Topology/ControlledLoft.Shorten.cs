using System.Globalization;

namespace Kerf.Modeling;

// A Curvature end's tangent shortened where its default length carries the loft past its sections (decision 3206)
internal static partial class ControlledLoft
{
    // How many shortened builds a loft that strays from a long curvature end tries, at most
    private const int MostShortenings = 4;

    // Past this share of its largest section's size a loft strays so far from its sections that, where shortening its
    // curvature end brings it closer, no try keeping within SmoothOvershoot refuses it (decision 3206)
    private const double GrossOvershoot = 1;

    // Set while a loft is built with its curvature ends shortened, so that build doesn't shorten in turn (decision 3206)
    private static readonly AsyncLocal<bool> Shortening = new();

    /// <summary>
    /// A loft built again with its curvature ends shortened (decision 3206): its result, and the warnings it raised,
    /// which are the step's in place of those of the build it replaces.
    /// </summary>
    private sealed class Shortened((ModelShape Made, LoftReport Report) built, IReadOnlyList<Diagnostic> warnings) : Exception
    {
        public (ModelShape Made, LoftReport Report) Built { get; } = built;
        public IReadOnlyList<Diagnostic> Warnings { get; } = warnings;
    }

    /// <summary>
    /// Where a Curvature end given no weight carries its end span past the loft's own size there (the larger of its
    /// largest section's size and the span's length: <see cref="Gross"/> past 1, a balloon), that end's tangent is
    /// shortened (its weight scaled by a factor, the second-derivative row refitted to the faces for it, decision 3257)
    /// and the loft built again, aiming at 5e-2 of its largest section's size in that span (decision 3206). G2 needs
    /// κ = |C'×C''|/|C'|³, so a shorter tangent meets the same curvature with a smaller C'' (as its square), and the bend
    /// stays near the section. At most <see cref="MostShortenings"/> extra builds; the search stops when a try keeps its
    /// span within 5e-2, or comes no closer by a tenth. Of the tries whose shortened spans are no longer a balloon, the
    /// closest that the independent measure confirms (<see cref="CurvatureUnconfirmed"/>) is thrown as
    /// <see cref="Shortened"/>, with a <c>loft-end-shortened</c> warning for each shortened end; straying elsewhere (another
    /// span, or an explicit weight at the other end) is the kept try's own <c>loft-overshoot</c> warning. Where no try
    /// qualifies, or the first comes no closer by a tenth (the length isn't the cause), returns: the default build
    /// stands, warned of as before. Never refuses.
    /// </summary>
    private static void Shorten(LoftReport.OvershootReport overshoot, int k, IReadOnlyList<Shape> given, ModelLoftOptions options, bool surface,
                                IReadOnlyList<IShape>? objects, ProofBudget? budget, IReadOnlyList<Section> sections)
    {
        if (Shortening.Value || Hinting.Value)
            return;
        static bool Free(SectionCondition end) => end is SectionCondition.Curvature { Weight: null };
        // Only a balloon: past the loft's own size (option C; S2 of review 1). Under it no new code runs, and the loft is the
        // same to the bit, warned of as before
        var atStart = Free(options.Start) && Gross(overshoot, 0) > GrossOvershoot;
        var atEnd = Free(options.End) && Gross(overshoot, k - 2) > GrossOvershoot;
        if (!atStart && !atEnd)
            return;
        int[] spans = atStart && atEnd ? (k == 2 ? [0] : [0, k - 2]) : atStart ? [0] : [k - 2];
        // The shortened spans' own figures: as a share of the largest section's size (what the search aims at), and by the
        // trigger's measure (what a kept try must be under)
        double Own(LoftReport.OvershootReport o) => spans.Max(s => o.Spans.IsDefault ? o.Largest.Value : o.Spans[s]);
        double Balloon(LoftReport.OvershootReport o) => spans.Max(s => Gross(o, s));
        ModelLoftOptions Scaled(double f) => options with
        {
            Start = atStart ? ((SectionCondition.Curvature)options.Start) with { Weight = f } : options.Start,
            End = atEnd ? ((SectionCondition.Curvature)options.End) with { Weight = f } : options.End,
        };
        // A balloon's bend (past its size) goes as the factor's square: each try aims at a quarter of the share by that,
        // and at least halves the factor. Rounded down to three figures so the weight reads plainly
        static double Step(double largest) => Math.Min(0.5, Math.Sqrt(0.25 * SmoothOvershoot / largest));
        var before = Own(overshoot);
        var f = Down(Step(before));
        var kept = new List<(double F, (ModelShape Made, LoftReport Report) Built, IReadOnlyList<Diagnostic> Warnings)>();
        for (int i = 0; i < MostShortenings; i++)
        {
            (ModelShape Made, LoftReport Report) built;
            IReadOnlyList<Diagnostic> warnings;
            // A try's warnings are the step's only where it is kept, raised again in place of the loft it replaces
            using (var trying = WarningLog.Trying())
            {
                try
                {
                    Shortening.Value = true;
                    built = Run(given, Scaled(f), surface, objects, budget);
                    warnings = trying.Raised;
                }
                catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
                {
                    break;
                }
                finally
                {
                    Shortening.Value = false;
                }
            }
            var own = Own(built.Report.Overshoot);
            // The first try no closer by a tenth: the length isn't the cause, and the default stands
            if (i == 0 && !(own < 0.9 * before))
                return;
            if (Balloon(built.Report.Overshoot) <= GrossOvershoot)
                kept.Add((f, built, warnings));
            // Within the share, or no longer coming closer by a tenth: shortening further doesn't help
            if (own <= SmoothOvershoot || !(own < 0.9 * before))
                break;
            before = own;
            f = Down(f * Step(own));
        }
        // The closest kept try (each kept is closer than the one before) that the surface built confirms. Its proof is not
        // taken on trust (round 2's Task A): one the measure doesn't confirm isn't kept, and the one before it is tried
        for (int j = kept.Count - 1; j >= 0; j--)
        {
            var (factor, built, warnings) = kept[j];
            if (atStart && CurvatureUnconfirmed(built.Made, built.Report.Start, options.Start, sections[0]) is not null
                || atEnd && CurvatureUnconfirmed(built.Made, built.Report.End, options.End, sections[^1]) is not null)
                continue;
            // The report gives the condition asked, and the weight the end was built with
            var report = built.Report with
            {
                Start = atStart && built.Report.Start is { } start ? start with { Requested = options.Start } : built.Report.Start,
                End = atEnd && built.Report.End is { } end ? end with { Requested = options.End } : built.Report.End,
            };
            var noted = new List<Diagnostic>(warnings);
            foreach (var (asked, first) in new[] { (atStart, true), (atEnd, false) })
                if (asked)
                    noted.Add(EndShortened(first, first ? 0 : k - 2, k, factor, Gross(overshoot, first ? 0 : k - 2), Gross(built.Report.Overshoot, first ? 0 : k - 2),
                        first ? sections[0] : sections[^1], (SectionCondition.Curvature)(first ? options.Start : options.End)));
            throw new Shortened((built.Made, report), noted);
        }
    }

    /// <summary>
    /// How far a span strays by the trigger's measure (decision 3206): its own figure over the loft's size there, the
    /// larger of its largest section's size and the span's length, so a slender strip (a rib, a flange) measures against
    /// its length, not its width. The whole loft's figure where it isn't measured span by span.
    /// </summary>
    private static double Gross(LoftReport.OvershootReport overshoot, int span) =>
        overshoot.Spans.IsDefault || span < 0 || span >= overshoot.Spans.Length
            ? overshoot.Largest.Value
            : overshoot.Spans[span] / Math.Max(1, overshoot.Lengths[span]);

    /// <summary>The note of a Curvature end the loft shortened (decision 3206), naming the end, the weight and what it avoided.</summary>
    private static Diagnostic EndShortened(bool start, int span, int k, double weight, double was, double now, Section section, SectionCondition.Curvature asked)
    {
        var which = start ? "start (section 1)" : $"end (section {k})";
        var diagnostic = Diagnostic.Warning(ModelingDiagnostics.LoftEndShortened, string.Create(CultureInfo.InvariantCulture,
            $"The curvature end at the {which} was built with a weight of {weight:G3}, not the default 1: at 1 its bend carried the loft {was:G3} of its size past its sections between sections {span + 1} and {span + 2} (its size there the larger of its largest section's size and the span's length), and at {weight:G3} only {now:G3}. Its curvature still matches the faces. To build the default shape instead, give the end a weight of 1."))
            .WithValue("section", start ? 0 : k - 1).WithValue("weight", weight).WithValue("default-largest-of-loft", was).WithValue("largest-of-loft", now);
        return diagnostic.WithShapes([section.Given, .. asked.Faces.Select(x => (Shape)x)]);
    }

    /// <summary>
    /// A Curvature end measured independently of its proof (decision 3206; written for shortened ends, and meant for any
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
        var bound = Math.Max(end.CurvatureFromRequestedBound?.Value ?? 0, end.CurvatureFromRequested?.Value ?? 0);
        var cache = new FaceCache();
        var hold = 1e-6 * Math.Max(1, section.Size);
        // The lateral faces only (S4 of review 1): a cap holding the section (a solid's end whose section isn't planar) has
        // every vertex on the section, and bends as the section's filling, not as the faces asked
        var corners = section.Given.Vertices().Select(v => v.Point).ToList();
        bool Cap(Face f) => f.Vertices().All(v => corners.Any(c => c.DistanceTo(v.Point) < hold));
        var sides = made.Faces().Where(f => !cache.Surface(f).TryGetPlane(out _) && !Cap(f)).ToList();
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
}
