using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// What a sweep through several sections says of itself: how far it runs on past them (kernel decision 83202), and that
/// its rail leans the section or turns it over (83204); and which hole of each section is which (83205).
/// </summary>
internal static class SweepThroughChecks
{
    /// <summary>The share of the path's length a sweep may run past its end sections without saying so.</summary>
    internal const double RunsOn = 1e-4;

    // A hole's partner must lie nearer its place than this share of the next nearest, both ways, as a loft's (decision 3249)
    private const double HoleRatio = 0.5;

    /// <summary>Says how far the sweep runs on past its sections.</summary>
    public static void Say(SweepMeasure measure)
    {
        if (measure.Through is not { } through)
            return;
        double length = measure.EdgeLengths.Sum();
        bool before = through.Before > RunsOn * length, after = through.After > RunsOn * length;
        if (before || after)
        {
            string ends = before && after ? $"{Number(through.Before)} before its first section and {Number(through.After)} past its last"
                : before ? $"{Number(through.Before)} before its first section" : $"{Number(through.After)} past its last section";
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepRunsOn,
                $"The sweep runs on {ends}, to the {(before && after ? "ends" : before ? "start" : "end")} of the path, carrying on as its sections were changing, so it ends at a size no section gave. To end it at its sections, end the path there (Trim), or put sections at the path's ends.")
                .WithValue("before", through.Before).WithValue("after", through.After));
        }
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

    private static ModelingException Refusal(DiagnosticCode code, string message, (string Name, double Value)[] values, params Shape[] shapes)
    {
        var error = Diagnostic.Error(code, message).WithShapes([.. shapes]);
        foreach (var (name, value) in values)
            error = error.WithValue(name, value);
        return Failures.Failed([error]);
    }
}
