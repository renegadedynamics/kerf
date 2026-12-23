using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// What a sweep through several sections says of itself: that it strays between its sections or runs on past them (kernel
/// decisions 83202, 83203), and that its rail leans the section or turns it over (83204); and which hole of each section
/// is which (83205).
/// </summary>
internal static class SweepThroughChecks
{
    /// <summary>The share of its sections' size past which a sweep says it swells or pinches between them, a smooth loft's
    /// (<see cref="ModelingDiagnostics.LoftOvershoot"/>): three circles swept bulge by a few per cent as a matter of course.</summary>
    internal const double Strays = 5e-2;

    /// <summary>The share in a frame that turns by itself, along a rail or about a direction, between two sections of one
    /// size, or where the turn makes the pinch: the sections as given needn't be turned or changed at all.</summary>
    internal const double FrameStrays = 1e-2;

    /// <summary>The share of the path's length a sweep may run past its end sections without saying so.</summary>
    internal const double RunsOn = 1e-4;

    // A hole's partner must lie nearer its place than this share of the next nearest, both ways, as a loft's (decision 3249)
    private const double HoleRatio = 0.5;

    /// <summary>The crease where a closed path closes past which a sweep says so, in degrees: past a fit's own error, and far
    /// under what is seen.</summary>
    internal const double Creases = 0.1;

    /// <summary>
    /// Says where the sweep strays between its sections, how far it runs on past them and how far its rail leans it between
    /// them. <paramref name="what"/> names what is swept: null for the sections' outlines, "hole 2" for a hole.
    /// </summary>
    public static void Say(SweepMeasure measure, ModelSweepOptions options, string? what = null)
    {
        string named = what is null ? "The sweep" : $"The sweep's {what}";
        if (measure.Through is not { } through)
            return;
        double length = measure.EdgeLengths.Sum();
        bool before = through.Before > RunsOn * length, after = through.After > RunsOn * length;
        // The holes stand where their sections do
        if (what is null && (before || after))
        {
            string ends = before && after ? $"{Number(through.Before)} before its first section and {Number(through.After)} past its last"
                : before ? $"{Number(through.Before)} before its first section" : $"{Number(through.After)} past its last section";
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepRunsOn,
                $"The sweep runs on {ends}, to the {(before && after ? "ends" : before ? "start" : "end")} of the path, carrying on as its sections were changing, so it ends at a size no section gave. To end it at its sections, end the path there (Trim), or put sections at the path's ends.")
                .WithValue("before", through.Before).WithValue("after", through.After));
        }

        if (through.Crease is { } crease && crease.Bend.Degrees > Creases)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepCreases,
                $"{named} creases by {Number(crease.Bend.Degrees, "G3")}° where the closed path starts and ends, at ({Number(crease.Point.X)}, {Number(crease.Point.Y)}, {Number(crease.Point.Z)}), and its shape depends on where the path starts: it runs smoothly through the sections from there round to there again, but not across it. Put more sections round the path, evenly on both sides of its start, to make both less.")
                .WithValue("degrees", crease.Bend.Degrees).WithValue("x", crease.Point.X).WithValue("y", crease.Point.Y).WithValue("z", crease.Point.Z));

        // The frame turns by itself along a rail or about an up direction; in the minimal-twist frame only the sections do
        bool turning = options.Frame is not ModelSweepFrame.MinimalTwistFrame;
        string blends = " The frame turns between the two, and the sweep blends one outline straight into the other as the frame sees it, turned: put more sections between them, or use ModelSweepFrame.MinimalTwist.";
        // Sections all of one size don't stray by their sizes: only their turn against the frame can make them
        bool oneSize = through.Spans.All(s => Alike(s.Swell) && Alike(s.Pinch));
        string turned = turning
            ? " The sections are all of one size, but turned to each other in the frame, which turns between them, and it is that turn the sweep strays in. More sections help only if each is turned as the frame turns. Sweep one of them alone, which the frame carries whole, or use ModelSweepFrame.MinimalTwist."
            : " The sections are all of one size, but turned to each other as they were given, and it is that turn the sweep strays in: put more sections between them, each turned part of the way.";
        Say(named, through, s => s.Swell, s => turning && Alike(s.Swell) ? FrameStrays : Strays, "swells", "larger",
            _ => oneSize ? turned : turning && through.Spans.Length == 1 ? blends : "");
        Say(named, through, s => s.Pinch, Limit, "narrows", "smaller", s => oneSize ? turned : Turned(s)
            ? $" The two are turned {Number(s.Turn.Degrees)}° to each other {(turning ? "in the frame, which turns between them" : "as they were given")}, and the sweep blends straight from one to the other, which cuts inside the turn: put more sections between them, each turned part of the way{(turning ? ", or use ModelSweepFrame.MinimalTwist" : "")}."
            : turning && through.Spans.Length == 1 ? blends : "");
        if (options.Frame is ModelSweepFrame.RailFrame && what is null && through.LargestLean.Radians > SweepChecks.TiltSaid.Radians)
            RailLeans(through.LargestLean, through.LeanPoint, ", between its sections, further than they do");
        return;

        // The turn accounts for half the pinch or more
        static bool Turned(SweepSpan s) => 1 - Math.Cos(s.Turn.Radians / 2) >= s.Pinch.Share / 2;

        static bool Alike(SweepStray s) => Math.Abs(s.FirstSize - s.SecondSize) <= 1e-3 * s.FirstSize;

        double Limit(SweepSpan s) => turning && (Turned(s) || Alike(s.Pinch)) ? FrameStrays : Strays;
    }

    private static void Say(string named, SweepThrough through, Func<SweepSpan, SweepStray> stray, Func<SweepSpan, double> limit,
                            string does, string than, Func<SweepSpan, string> why)
    {
        SweepSpan? worst = null;
        foreach (var span in through.Spans)
            if (stray(span).Share > limit(span) && (worst is null || stray(span).Share > stray(worst).Share))
                worst = span;
        if (worst is null)
            return;
        var s = stray(worst);
        string size = s.Measure == SweepSize.Area ? "in area" : "across";
        string cause = why(worst);
        if (cause.Length == 0)
            cause = " It runs smoothly through every section, so where their sizes change sharply it strays between their neighbors. Put sections between them, or loft them along the path with ModelLoftOptions.Centerline and LoftInterpolation.NoOvershoot.";
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepOvershoot,
            $"{named} {does} between {Sections(worst)} to {Size(s.Size)} {size} at ({Number(s.Point.X)}, {Number(s.Point.Y)}, {Number(s.Point.Z)}), where they are {Size(s.FirstSize)} and {Size(s.SecondSize)}: {(s.Share * 100).ToString("G3", CultureInfo.InvariantCulture)}% {than} than either{(s.Measure == SweepSize.Area ? " (as the side of a square of its area)" : "")}.{cause}")
            .WithValue("largest", s.Share).WithValue("size", s.Size).WithValue("first-size", s.FirstSize).WithValue("second-size", s.SecondSize)
            .WithValue("span", worst.First).WithValue("next", worst.Second).WithValue("at", s.Abscissa)
            .WithValue("x", s.Point.X).WithValue("y", s.Point.Y).WithValue("z", s.Point.Z).WithValue("threshold", limit(worst)));

        static string Sections(SweepSpan span) => (span.First, span.Second) switch
        {
            ( >= 0, >= 0) => $"sections {span.First + 1} and {span.Second + 1}",
            ( >= 0, _) => $"section {span.First + 1} and the path's closing point",
            _ => $"the path's closing point and section {span.Second + 1}",
        };
    }

    /// <summary>Says a rail's frame leans the section off square to the path, and by how much.</summary>
    public static void RailLeans(Angle tilt, Point3D at, string where) =>
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepTilted,
            $"The section tilts {Number(tilt.Degrees, "G4")}° off square to the path at ({Number(at.X)}, {Number(at.Y)}, {Number(at.Z)}){where}: each point of the path faces the rail's point at the same fraction of its length, which lies ahead or behind there, so the sweep holds less than the section's area times the path's length. Give a rail whose points keep level with the path's, or use ModelSweepFrame.MinimalTwist to keep it square.")
            .WithValue("degrees", tilt.Degrees).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z));

    /// <summary>Says where the rail passes so near the path that the section turns over.</summary>
    public static void RailPasses(SweepRailPass pass) =>
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepTurnsOver,
            $"The section turns by {Number(pass.Turn.Degrees, "G4")}° within {Number(pass.Within, "G3")} of the path, at ({Number(pass.Point.X)}, {Number(pass.Point.Y)}, {Number(pass.Point.Z)}), where the rail passes {Number(pass.Distance, "G3")} from the path: it faces the rail, which goes from one side of the path to the other there, so the sweep is wrung. Keep the rail to one side of the path, further from it than the section reaches.")
            .WithValue("degrees", pass.Turn.Degrees).WithValue("within", pass.Within).WithValue("distance", pass.Distance).WithValue("at", pass.Abscissa)
            .WithValue("x", pass.Point.X).WithValue("y", pass.Point.Y).WithValue("z", pass.Point.Z));

    /// <summary>
    /// The sections' holes, each followed through every section: a hole's partner in the next section is the one nearest its
    /// place in the frame that carries them, measured from the outline's middle in sizes of the outline, mutually, and by at
    /// least twice the next nearest. Sections whose holes differ in number (a point has none), or whose holes can't be told
    /// apart, are refused.
    /// </summary>
    public static List<List<Wire>> HoleChains(IReadOnlyList<Shape> sections, Wire path, SweepOptions kernel)
    {
        var holes = sections.Select(s => s.IsVertex() ? [] : (IReadOnlyList<Wire>)((Face)s).InnerWires()).ToList();
        int n = holes.Max(h => h.Count);
        if (n == 0)
            return [];
        for (int s = 0; s < sections.Count; s++)
            if (holes[s].Count != holes[0].Count)
                throw Refusal(ModelingDiagnostics.SweepHolesDiffer,
                    $"The sweep's sections have different numbers of holes: section 1 has {holes[0].Count} and section {s + 1} {(sections[s].IsVertex() ? "is a point, with none" : $"has {holes[s].Count}")}. A sweep through several sections carries each hole through every one of them. Give each as many holes, or sweep the outlines and take the holes away after.",
                    [("section", s), ("holes", holes[s].Count), ("first-holes", holes[0].Count)], sections[0], sections[s]);
        var places = n == 1 ? null : Places(sections, holes, path, kernel);
        var chains = Enumerable.Range(0, n).Select(h => new List<Wire> { holes[0][h] }).ToList();
        int[] at = [.. Enumerable.Range(0, n)];
        for (int s = 0; s + 1 < sections.Count; s++)
        {
            int[] match = places is null ? [0] : Matched(places[s], places[s + 1], s, sections);
            for (int h = 0; h < n; h++)
            {
                at[h] = match[at[h]];
                chains[h].Add(holes[s + 1][at[h]]);
            }
        }
        return chains;
    }

    private static int[] Matched((double X, double Y)[] from, (double X, double Y)[] to, int s, IReadOnlyList<Shape> sections)
    {
        int n = from.Length;
        double Between(int a, int b) => Math.Sqrt((from[a].X - to[b].X) * (from[a].X - to[b].X) + (from[a].Y - to[b].Y) * (from[a].Y - to[b].Y));
        var match = new int[n];
        for (int h = 0; h < n; h++)
        {
            var ahead = Enumerable.Range(0, n).OrderBy(j => Between(h, j)).ToList();
            int best = ahead[0];
            double near = Between(h, best), next = Math.Min(Between(h, ahead[1]), Enumerable.Range(0, n).Where(i => i != h).Min(i => Between(i, best)));
            if (!(near <= HoleRatio * next))
                throw Refusal(ModelingDiagnostics.SweepHolesAmbiguous,
                    $"Hole {h + 1} of section {s + 1} can't be told from the others in section {s + 2}: carried along the path, it comes no nearer than {Number(next > 0 ? near / next : 1, "G3")} of the way to the next nearest, past {Number(HoleRatio)}. Turn the sections alike in the frame, put sections between them, or sweep the holes by themselves and take them away.",
                    [("section", s), ("hole", h), ("ratio", next > 0 ? near / next : 1)], sections[s], sections[s + 1]);
            match[h] = best;
        }
        return match;
    }

    // Each hole's middle in the frame carrying its section, from the outline's middle, in sizes of the outline
    private static List<(double X, double Y)[]> Places(IReadOnlyList<Shape> sections, List<IReadOnlyList<Wire>> holes, Wire path, SweepOptions kernel)
    {
        var frames = Failures.Get(Sweeps.PathFrames(path, kernel), () => "the path's frames").Edges.SelectMany(e => e).ToList();
        var places = new List<(double X, double Y)[]>();
        for (int s = 0; s < sections.Count; s++)
        {
            var outer = ((Face)sections[s]).OuterWire().ValueOrFailure();
            var middle = Middle(outer);
            var frame = frames.MinBy(f => f.Point.DistanceTo(middle));
            double size = Math.Sqrt(Failures.Get(ShapeFactory.FromWire(outer), () => "a section's outline").Area);
            places.Add([.. holes[s].Select(h => Middle(h) - middle).Select(d => (d.Dot(frame.Normal) / size, d.Dot(frame.Binormal) / size))]);
        }
        return places;
    }

    private static Point3D Middle(Wire wire) => Failures.Get(ShapeFactory.FromWire(wire), () => "a section's outline").Center();

    private static string Number(double value, string format = "G6") => value.ToString(format, CultureInfo.InvariantCulture);

    // To three figures: a circle's width is read 0.03% short
    private static string Size(double value) => double.Parse(value.ToString("G3", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture).ToString("G6", CultureInfo.InvariantCulture);

    private static ModelingException Refusal(DiagnosticCode code, string message, (string Name, double Value)[] values, params Shape[] shapes)
    {
        var error = Diagnostic.Error(code, message).WithShapes([.. shapes]);
        foreach (var (name, value) in values)
            error = error.WithValue(name, value);
        return Failures.Failed([error]);
    }
}
