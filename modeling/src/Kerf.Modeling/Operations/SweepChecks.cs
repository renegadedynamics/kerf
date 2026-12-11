using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A sweep's options as the kernel's, and what the sweep will meet, measured before it is built and refused where it would
/// be wrong (kernel decisions 86003 to 86005, 86007): a direction <see cref="ModelSweepFrame.Up(Vector3D)"/> along the path,
/// a corner not asked for, two corners whose trims overlap, a bend tighter than the sections reach.
/// </summary>
internal static class SweepChecks
{
    // A direction within this of the path's tangent (radians) can't say how the section turns there
    private const double UpAlongPath = 1e-3;

    /// <summary>The kernel's options for the layer's: the frame asked and no other, corners from 1e-5° on.</summary>
    public static SweepOptions KernelOptions(ModelSweepOptions options, bool makeSolid)
    {
        var frame = options.Frame switch
        {
            ModelSweepFrame.UpFrame up => new SweepOptions { Frame = SweepFrame.Binormal, Binormal = up.Direction.ToDirection() },
            ModelSweepFrame.RailFrame rail => new SweepOptions
            {
                Frame = SweepFrame.Auxiliary, AuxiliaryPath = TopoUtil.AsWire(rail.Spine), MatchAuxiliaryPathByLength = true,
            },
            _ => new SweepOptions { Frame = SweepFrame.MinimalTwist },
        };
        return frame with
        {
            TryOtherFrames = false,
            MakeSolid = makeSolid,
            Transition = options.Corners == SweepCorners.Round ? TransitionMode.RoundCorner : TransitionMode.RightCorner,
            CornerAngle = Constants.AngularTolerance,
        };
    }

    /// <summary>The report of a sweep of nothing.</summary>
    public static SweepReport Nothing(ModelSweepOptions options) =>
        new(options.Frame, Angle.FromRadians(0), null, 0, double.PositiveInfinity, 0, 0, Point3D.Origin, []);

    /// <summary>
    /// What a sweep of <paramref name="profiles"/> along <paramref name="path"/> will meet, or the layer's refusal where it
    /// would be wrong.
    /// </summary>
    public static SweepReport Measured(IReadOnlyList<Shape> profiles, Wire path, ModelSweepOptions options, SweepOptions kernel)
    {
        if (options.Frame is ModelSweepFrame.UpFrame up)
            UpAcrossPath(path, up.Direction);
        Reversals(path);
        var measure = Failures.Get(Sweeps.Measure(profiles, path, kernel), () => "the sweep's measure");
        var corners = Corners(measure, options.Corners);
        var bend = measure.Tightest;
        if (bend.Ratio >= 1 || !bend.Proven)
            throw Refusal(ModelingDiagnostics.SweepTooTight, Text(bend.Proven
                ? (FormattableString)$"The section reaches {bend.Extent:G6} towards the centre of a bend of the path of radius {bend.Radius:G6}, {bend.Abscissa:G6} along it, at ({bend.Point.X:G6}, {bend.Point.Y:G6}, {bend.Point.Z:G6}): past the centre, so the sweep would fold back through itself. Make the section smaller there, or the bend gentler."
                : $"That the section stays inside the bends of the path couldn't be proved: near ({bend.Point.X:G6}, {bend.Point.Y:G6}, {bend.Point.Z:G6}), {bend.Abscissa:G6} along it, where its radius is {bend.Radius:G6}, the section may reach {bend.Extent:G6} towards the centre. Make the section smaller there, or the bend gentler."),
                [("radius", bend.Radius), ("extent", bend.Extent), ("at", bend.Abscissa), ("x", bend.Point.X), ("y", bend.Point.Y), ("z", bend.Point.Z)]);
        return new SweepReport(options.Frame, Angle.FromRadians(measure.LargestTwist),
                               measure.ClosingTwist is { } c ? Angle.FromRadians(c) : null, bend.Ratio, bend.Radius, bend.Extent, bend.Abscissa,
                               bend.Point, corners);
    }

    // The corners: refused unless a rule was asked, a turn back on itself always, and two whose trims overlap along an edge
    private static ImmutableArray<SweepCorner> Corners(SweepMeasure measure, SweepCorners rule)
    {
        double least = Constants.AngularTolerance.Radians;
        var corners = ImmutableArray.CreateBuilder<SweepCorner>();
        foreach (var join in measure.Joins.Where(j => j.Turn > least))
        {
            double degrees = join.Turn * 180 / Math.PI;
            if (join.Turn >= Math.PI * (1 - 1e-9))
                throw Refusal(ModelingDiagnostics.SweepCorner, Text($"The path turns back on itself at join {join.Index}, at ({join.Point.X:G6}, {join.Point.Y:G6}, {join.Point.Z:G6}): no section can turn that corner."),
                              [("join", join.Index), ("angle", degrees)]);
            if (rule == SweepCorners.Refuse)
                throw Refusal(ModelingDiagnostics.SweepCorner, Text($"The path has a corner at join {join.Index}, at ({join.Point.X:G6}, {join.Point.Y:G6}, {join.Point.Z:G6}), where it turns by {degrees:G6}°. Choose what the sweep does there with Corners = SweepCorners.Round or SweepCorners.Mitred, or round the path's corner."),
                              [("join", join.Index), ("angle", degrees)]);
            corners.Add(new SweepCorner(join.Index, join.Point, Angle.FromRadians(join.Turn), rule));
        }

        // Each corner trims the inside of the edges either side of it by the section's reach inside the turn times the
        // tangent of half its angle; an edge trimmed from both ends by more than its length leaves the sweep crossing itself
        int edges = measure.EdgeLengths.Length;
        var trims = new double[edges];
        foreach (var join in measure.Joins.Where(j => j.Turn > least))
        {
            double half = Math.Tan(join.Turn / 2);
            trims[join.Index] += join.ReachBefore * half;
            trims[(join.Index + 1) % edges] += join.ReachAfter * half;
        }

        for (int e = 0; e < edges; e++)
            if (trims[e] > measure.EdgeLengths[e])
                throw Refusal(ModelingDiagnostics.SweepCornerTooTight, Text($"The section is too large for the corners at the ends of the path's edge {e}: they trim {trims[e]:G6} from its inside, more than its length, {measure.EdgeLengths[e]:G6}, so the sweep would cross itself. Make the section smaller, or the edge longer."),
                              [("edge", e), ("trimmed", trims[e]), ("length", measure.EdgeLengths[e])]);
        return corners.ToImmutable();
    }

    // A join where the path turns back on itself, refused before the kernel lays its laws (whose corner there has no plane):
    // the edges' own tangents, in the path's order
    private static void Reversals(Wire path)
    {
        var edges = path.Edges().ToList();
        int joins = path.IsClosed ? edges.Count : edges.Count - 1;
        for (int i = 0; i < joins; i++)
        {
            Vector3D before = edges[i].TangentAt(1.0).Normalized(), after = edges[(i + 1) % edges.Count].TangentAt(0.0).Normalized();
            if (before.Dot(after) < 0 && before.Cross(after).Magnitude < 1e-9)
            {
                var at = edges[i].PositionAt(1.0);
                throw Refusal(ModelingDiagnostics.SweepCorner, Text($"The path turns back on itself at join {i}, at ({at.X:G6}, {at.Y:G6}, {at.Z:G6}): no section can turn that corner."),
                              [("join", i), ("angle", 180.0)]);
            }
        }
    }

    // An up direction mustn't run along the path: sampled on the path's own frames, 64 to an edge
    private static void UpAcrossPath(Wire path, Vector3D up)
    {
        var frames = Failures.Get(Sweeps.PathFrames(path, new SweepOptions { Frame = SweepFrame.MinimalTwist }), () => "the path's frames");
        var direction = up.Normalized();
        foreach (var frame in frames.Edges.SelectMany(e => e))
        {
            if (frame.Tangent.Normalized().Cross(direction).Magnitude < UpAlongPath)
                throw Refusal(ModelingDiagnostics.SweepUpAlongPath, Text($"The up direction ({Formatting.Number(up.X)}, {Formatting.Number(up.Y)}, {Formatting.Number(up.Z)}) runs along the path at ({frame.Point.X:G6}, {frame.Point.Y:G6}, {frame.Point.Z:G6}), so it can't say how the section turns there. Give a direction across the path, or ModelSweepFrame.MinimalTwist."),
                              [("x", frame.Point.X), ("y", frame.Point.Y), ("z", frame.Point.Z)]);
        }
    }

    private static string Text(FormattableString text) => text.ToString(CultureInfo.InvariantCulture);

    private static ModelingException Refusal(DiagnosticCode code, string message, (string Name, double Value)[] values)
    {
        var error = Diagnostic.Error(code, message);
        foreach (var (name, value) in values)
            if (double.IsFinite(value))
                error = error.WithValue(name, value);
        return Failures.Failed([error]);
    }
}
