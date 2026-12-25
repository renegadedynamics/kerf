using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// The creases of a network surface built exactly (decision 84103). The kernel brings curves that cross at fractions of
/// their own to shared ones by a map linear between crossings, so each curve's speed jumps at every crossing by its own
/// ratio. Along the curves that changes nothing; between them the surface's normal jumps: a crease along the whole of the
/// curve across, which no curve given has. Where the crease is 0.003° or more the kernel then uses a smooth map (decision
/// 84101), so one is left, and warned of, only where the smooth surface can't be had: it would take over four times the
/// poles, bend much more sharply or fold (decision 84107), the network is closed, or the smooth construction fails; the
/// kernel's warning gives the reason, and this one passes it on in its place. A second cause the smooth map doesn't touch: curves in
/// pieces, as arcs of 150° or more are, whose weights turn at their joints where the curves across them don't.
/// </summary>
internal static partial class NetworkBuilder
{
    // A crease of less isn't warned of: 0.003 degrees, where a fillet beside one is first held to a smaller radius (decision
    // 84103: 0.4% at 0.003, 4% at 0.03, 12% at 0.12, 26% at 0.39, 43% at 1.1)
    internal const double CreaseLimit = 0.003 * Math.PI / 180;

    /// <summary>The largest turn of the normal across a knot line: the angle, where, and the curve the line follows (its
    /// family and number; -1 where it follows none); and a curve across it that is made of pieces joining there, if any.</summary>
    private readonly record struct Crease(double Angle, Point3D At, bool AlongRail, int Curve, Strand? Joined);

    /// <summary>
    /// The largest crease the construction made. A crease can only lie on a knot repeated as often as the degree, where the
    /// surface's row of poles is its line there and the rows either side give the slopes across, so the turn is computed
    /// from the poles, not by differences; along the line it is taken on every span, every peak refined. A line where a
    /// curve given turns a corner is that curve's own and isn't counted: on a curve that is smooth the construction makes
    /// no turn at all.
    /// </summary>
    private static Crease? Creases(BSplineSurface surface, Measured measure, List<Strand> sections, List<Strand> rails, CancellationToken token)
    {
        Crease? worst = null;
        var poles = surface.ControlPoints;
        foreach (bool alongRail in (bool[])[true, false])
        {
            // Lines of constant u (along the rails) lie across the sections, and of constant v across the rails
            var (knots, multiplicities, degree) = alongRail ? (surface.UKnots, surface.UMultiplicities, surface.UDegree) : (surface.VKnots, surface.VMultiplicities, surface.VDegree);
            bool isRound = alongRail ? surface.IsUPeriodic : surface.IsVPeriodic;
            int rows = alongRail ? surface.UControlPointCount : surface.VControlPointCount;
            var (lines, curves) = alongRail ? (measure.U, measure.RailAtU) : (measure.V, measure.SectionAtV);
            var (across, along) = alongRail ? (measure.V, surface.VKnots) : (measure.U, surface.UKnots);
            var (crossing, family) = alongRail ? (measure.SectionAtV, sections) : (measure.RailAtU, rails);
            int each = (surface.IsURational || surface.IsVRational ? 2 : 1) * (Math.Max(surface.UDegree, surface.VDegree) + 2);
            double[] sites = DenseMeasure.Sites(along[0], along[^1], [.. along], each);
            int row = 0;
            // Round a closed network the seam is a line like the others, its row of poles the first
            for (int k = isRound ? 0 : 1; k + 1 < knots.Count; k++)
            {
                Cancellation.ThrowIfRequested(token);
                row += k == 0 ? 0 : multiplicities[k];
                if (multiplicities[k] < degree)
                    continue;
                BSplineCurve3D before = Row(surface, poles, alongRail, (row + rows - 1) % rows), line = Row(surface, poles, alongRail, row), after = Row(surface, poles, alongRail, (row + 1) % rows);
                double Turn(double t)
                {
                    var p = line.Evaluate(t);
                    var tangent = line.Derivative(t, 1);
                    Vector3D a = (p - before.Evaluate(t)).Cross(tangent), b = (after.Evaluate(t) - p).Cross(tangent);
                    // Where a side has collapsed (a tip) there is no normal to turn
                    double least = 1e-12 * measure.Scale * measure.Scale;
                    return a.Magnitude > least && b.Magnitude > least ? Math.Atan2(a.Cross(b).Magnitude, a.Dot(b)) : 0;
                }
                if (across.Any(t => Turn(t) > CreaseLimit))
                    continue;
                var (angle, at) = DenseMeasure.LargestAt(Turn, sites, CreaseLimit);
                if (angle > (worst?.Angle ?? 0))
                {
                    int near = Enumerable.Range(0, lines.Length).MinBy(i => Math.Abs(lines[i] - knots[k]));
                    var joined = Enumerable.Range(0, across.Length).Where(i => crossing[i] >= 0 && JoinsAt(family[crossing[i]], line.Evaluate(across[i]), 1e-8 * measure.Scale))
                        .Select(i => family[crossing[i]]).FirstOrDefault();
                    worst = new Crease(angle, line.Evaluate(at), alongRail, Math.Abs(lines[near] - knots[k]) <= 1e-9 * (knots[^1] - knots[0]) ? curves[near] : -1, joined);
                }
            }
        }
        return worst;
    }

    // Whether the curve, as the B-spline the kernel builds with, is made of pieces that join at the point
    private static bool JoinsAt(Strand strand, Point3D at, double within) => strand.Curve.ToBSpline().TryGetValue(out var b)
        && Enumerable.Range(1, Math.Max(0, b.Knots.Count - 2)).Any(k => b.Multiplicities[k] >= b.Degree && b.Evaluate(b.Knots[k]).DistanceTo(at) <= within);

    // A row of the surface's poles (or a column) as a curve along the other direction
    private static BSplineCurve3D Row(BSplineSurface surface, Grid<Point3D> grid, bool ofConstantU, int row)
    {
        int count = ofConstantU ? surface.VControlPointCount : surface.UControlPointCount;
        var poles = new Point3D[count];
        for (int k = 0; k < count; k++)
            poles[k] = ofConstantU ? grid[row, k] : grid[k, row];
        double[] weights = [];
        if (surface.IsURational || surface.IsVRational)
        {
            var given = surface.Weights;
            weights = [.. Enumerable.Range(0, count).Select(k => ofConstantU ? given[row, k] : given[k, row])];
        }
        return ofConstantU
            ? new BSplineCurve3D(poles, [.. surface.VKnots], [.. surface.VMultiplicities], surface.VDegree, surface.IsVPeriodic, weights)
            : new BSplineCurve3D(poles, [.. surface.UKnots], [.. surface.UMultiplicities], surface.UDegree, surface.IsUPeriodic, weights);
    }

    // Warned of past the limit, on a surface built exactly: a fitted one has no knot repeated
    private static void WarnOfCreases(BSplineSurface surface, Measured measure, List<Strand> sections, List<Strand> rails, IReadOnlyList<Diagnostic> kernel, bool canFit, CancellationToken token)
    {
        if (Creases(surface, measure, sections, rails, token) is not { } crease || !(crease.Angle > CreaseLimit))
            return;
        double degrees = crease.Angle * 180 / Math.PI;
        string name = crease.AlongRail ? "rail" : "section";
        const string fit = "Fit it within its tolerance (NetworkSurfaceOptions.Fit, NetworkFit.WithinTolerance), which is smooth";
        string why, wayRound;
        // The kernel's reason (its warning isn't handed on: one crease, one warning), or 4 where the curves' own pieces make it
        double? said = kernel.FirstOrDefault(d => d.Code == ConstructionDiagnostics.GordonCreased) is { } left && left.TryGetValue("reason", out double its) ? its : null;
        double reason = said ?? 3;
        // The kernel takes the largest turn at samples and this refines it, so one at the very limit is past it only here:
        // the kernel left it as too slight to smooth, and so it is
        if (said is null && canFit && crease.Joined is null && crease.Angle < 1.05 * CreaseLimit)
            return;
        if (crease.Joined is { } joined)
        {
            // Respacing the crossings, or smoothing the map between them, does nothing for this one
            reason = 4;
            why = $"{joined.Name} {joined.Index + 1} is made of pieces that join there, as an arc of 150° or more is, and the exact construction bends where they do";
            wayRound = canFit ? $"{fit}, or end the curves at the join and build a surface each side of it." : "End the closed curves at the join and build a surface each side of it.";
        }
        else
        {
            why = $"its curves cross the {name}s at different fractions of their lengths, and the exact construction bends where they do";
            // Why no smooth surface was made in its place, and only what would help there
            wayRound = !canFit ? "A closed network isn't smoothed. Space the crossings alike along every curve."
                : reason == 2 ? $"The smooth form would bend much more sharply than this one, or fold, for the crossings are spaced too unevenly. Space them more alike along every curve. A fit (NetworkSurfaceOptions.Fit) has no crease, but may bend as sharply, or fold and be refused."
                : reason == 1 ? $"The smooth form would take over four times the poles, as where each curve has knots of its own or there are many curves. {fit}, or make each family's curves through as many points spaced alike."
                : $"The smooth form couldn't be made. {fit}, or space the crossings alike along every curve.";
        }
        var warning = Diagnostic.Warning(ModelingDiagnostics.NetworkCreased, string.Create(CultureInfo.InvariantCulture,
                $"The network surface has a crease of {degrees:G3}° between its curves{(crease.Curve >= 0 ? $", along {name} {crease.Curve + 1}" : "")}, at its largest near {Formatting.Point(crease.At)}: {why}. Thicken, Hollow and Offset will fail on it, and a fillet beside it may fail or be held to a smaller radius. {wayRound}"))
            .WithValue("angle", degrees).WithValue("reason", reason);
        if (crease.Curve >= 0)
            warning = warning.WithValue(name, crease.Curve);
        WarningLog.Raise(Located(warning, crease.At));
    }
}
