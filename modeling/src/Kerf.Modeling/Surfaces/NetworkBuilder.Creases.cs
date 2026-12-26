using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// The crease left in a network surface built exactly (decision 84103). The kernel brings curves that cross at fractions of
/// their own to shared ones by a map linear between crossings, so each curve's speed jumps at every crossing by its own
/// ratio. Along the curves that changes nothing; between them the surface's normal jumps: a crease along the whole of the
/// curve across, which no curve given has. Where the crease is 0.003° or more the kernel then uses a smooth map (decision
/// 84101), so one is left only where the smooth surface can't be had, or where no such map would take it out: at the joints
/// of curves in pieces, as arcs of 150° or more are, whose weights turn there where the curves across them don't, and on a
/// line where a curve given turns a corner. The kernel measures the crease and gives the reason; this names the curves, and
/// what would help, in one warning in place of the kernel's. Nothing is measured again, so the two can't disagree.
/// </summary>
internal static partial class NetworkBuilder
{
    // The kernel's reasons (GordonCreased), and Pieces where this finds curves in pieces joining on the line whatever it says
    private const int TooLarge = 1, Fairer = 2, Pieces = 4, Corner = 5, Closed = 6;

    // Whether the curve, as the B-spline the kernel builds with, is made of pieces that join smoothly at the point
    private static bool JoinsAt(Strand strand, Point3D at, double within) => strand.Curve.ToBSpline().TryGetValue(out var b)
        && Enumerable.Range(1, Math.Max(0, b.Knots.Count - 2)).Any(k => b.Multiplicities[k] >= b.Degree && b.Evaluate(b.Knots[k]).DistanceTo(at) <= within
            && Turn(b.Derivative(b.Knots[k] - 1e-7 * (b.Knots[k] - b.Knots[k - 1]), 1), b.Derivative(b.Knots[k], 1)) < 1e-5);

    private static double Turn(Vector3D a, Vector3D b) => Math.Atan2(a.Cross(b).Magnitude, a.Dot(b));

    // Hands on the kernel's warning of a crease, if it gave one, by the names of the network's curves
    private static void WarnOfCrease(BSplineSurface surface, Measured measure, List<Strand> sections, List<Strand> rails, IReadOnlyList<Diagnostic> kernel, bool canFit)
    {
        if (kernel.FirstOrDefault(d => d.Code == ConstructionDiagnostics.GordonCreased) is not { } left)
            return;
        double Value(string name) => left.TryGetValue(name, out double value) ? value : double.NaN;
        double degrees = Value("angle");
        var at = new Point3D(Value("x"), Value("y"), Value("z"));
        // A line of constant u lies along the rails, across the sections
        bool alongRail = left.TryGetValue("u", out double line);
        if (!alongRail)
            line = Value("v");
        string name = alongRail ? "rail" : "section";
        var (lines, curves, knots) = alongRail ? (measure.U, measure.RailAtU, surface.UKnots) : (measure.V, measure.SectionAtV, surface.VKnots);
        var (across, crossing, family) = alongRail ? (measure.V, measure.SectionAtV, sections) : (measure.U, measure.RailAtU, rails);
        int near = Enumerable.Range(0, lines.Length).MinBy(i => Math.Abs(lines[i] - line));
        int curve = Math.Abs(lines[near] - line) <= 1e-9 * (knots[^1] - knots[0]) ? curves[near] : -1;
        double reason = Value("reason");
        var joined = reason == Corner ? null : Enumerable.Range(0, across.Length)
            .Where(i => crossing[i] >= 0 && JoinsAt(family[crossing[i]], alongRail ? surface.Evaluate(line, across[i]) : surface.Evaluate(across[i], line), 1e-8 * measure.Scale))
            .Select(i => family[crossing[i]]).FirstOrDefault();
        const string fit = "Fit it within its tolerance (NetworkSurfaceOptions.Fit, NetworkFit.WithinTolerance), which leaves no crease";
        // Of networks left for reason 2 a sixth were as fair fitted, for reason 1 over half (decision 84107)
        const string look = "look at it first, as a fit through unevenly spaced crossings can bend much more sharply between the curves";
        string why, wayRound;
        if (joined is not null || reason == Pieces)
        {
            // Respacing the crossings, or smoothing the map between them, does nothing for this one
            reason = Pieces;
            why = $"{(joined is null ? "a curve across it" : $"{joined.Name} {joined.Index + 1}")} is made of pieces that join there, as an arc of 150° or more is, and the exact construction bends where they do";
            wayRound = canFit ? $"{fit}, or end the curves at the join and build a surface each side of it." : "End the closed curves at the join and build a surface each side of it.";
        }
        else if (reason == Corner)
        {
            why = "a curve given turns a corner on that line, and away from that curve the surface turns there by more than the corner does";
            // Parted at their corners, all 32 networks tried gave parts that thicken; with the corners rounded none of 8 did
            wayRound = "End the curves at the corner and build a surface each side of it. A corner rounded with a piece of its own takes away the crease but not the joins, which Thicken refuses all the same.";
        }
        else
        {
            why = $"its curves cross the {name}s at different fractions of their lengths, and the exact construction bends where they do";
            // Why no smooth surface was made in its place, and only what would help there
            wayRound = reason == Closed || !canFit ? "A closed network isn't smoothed. Space the crossings alike along every curve."
                : reason == Fairer ? $"The smooth form would bend much more sharply than this one, or fold, for the crossings are spaced too unevenly. Spacing them more alike along every curve usually helps; if Thicken then refuses the surface though nothing is warned of, its creases are under 0.003°, and fitting it takes them out. Fitting this one isn't advised: a fit (NetworkSurfaceOptions.Fit) leaves no crease, but most bend more sharply still between the curves, or fold and are refused."
                : reason == TooLarge ? $"The smooth form would take over four times the poles, as where each curve has knots of its own or there are many curves. {fit}, but {look}{(sections.Count < 8 && rails.Count < 8 ? "; or make each family's curves through as many points spaced alike" : ". With eight curves or more a family, spacing the crossings alike still leaves over half as they were")}."
                : $"The smooth form couldn't be made, or failed a check that this one passes. {fit}, but {look}; or space the crossings alike along every curve.";
        }
        var warning = Diagnostic.Warning(ModelingDiagnostics.NetworkCreased, string.Create(CultureInfo.InvariantCulture,
                $"The network surface has a crease of {degrees:G3}° between its curves{(curve >= 0 ? $", along {name} {curve + 1}" : "")}, at its largest near {Formatting.Point(at)}: {why}. Thicken, Hollow and Offset will fail on it, and a fillet beside it may fail or be held to a smaller radius. {wayRound}"))
            .WithValue("angle", degrees).WithValue("reason", reason);
        if (curve >= 0)
            warning = warning.WithValue(name, curve);
        WarningLog.Raise(Located(warning, at));
    }
}
