using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A sweep's options as the kernel's, and what the sweep will meet, measured before it is built and refused where it would
/// be wrong (kernel decisions 3383 to 3385, 3387): a direction <see cref="ModelSweepFrame.Up(Vector3D)"/> along the path,
/// a corner not asked for, two corners whose trims overlap, a bend tighter than the sections reach.
/// </summary>
internal static class SweepChecks
{
    // A direction within this of the path's tangent (radians) can't say how the section turns there
    private const double UpAlongPath = 1e-3;

    /// <summary>The tilt off square past which a sweep under <see cref="ModelSweepFrame.Up(Vector3D)"/> says so: 1°.</summary>
    internal static Angle TiltSaid { get; } = Angle.FromDegrees(1);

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

    /// <summary>
    /// Whether a sweep of <paramref name="sections"/>' edges along <paramref name="path"/> makes only exact surfaces: a path of
    /// lines and circular arcs in the minimal-twist frame, which carries a section without turning it about a line or an
    /// arc, and sections of lines and circles, which sweep out planes, cylinders, cones and tori; anything else is fitted.
    /// </summary>
    public static bool Exact(Wire path, IEnumerable<Edge> sections, ModelSweepOptions options) =>
        options.Frame is ModelSweepFrame.MinimalTwistFrame && !path.IsClosed
        && path.Edges().All(e => e.GeometryKind is GeometryKind.Line or GeometryKind.Circle)
        && sections.All(e => e.GeometryKind is GeometryKind.Line or GeometryKind.Circle);

    // The coarsest fit, for the sections' reach, that a sweep is fitted to without saying so: the 1e-4 of it a sweep was
    // fitted to before 0.13, so a sweep is said as inexact for the same reaches as then, below 1e-2
    private const double Said = 1e-4;

    /// <summary>
    /// The kernel's options with the swept surfaces' fit tolerance: <see cref="ModelSweepOptions.Tolerance"/> as given,
    /// where it is; otherwise the sweep rule's (<see cref="ModelingTolerances.Sweep"/>, decision 97805; review 1's M1 before):
    /// 1e-5 of the sections' reach <paramref name="reach"/> or 1e-7 of the part's size <paramref name="part"/> (the path's and
    /// sections' box diagonal), whichever is smaller, at least 1e-6 and the numeric floor, so a small sweep is fitted as
    /// closely, for its size, as a larger one; where the floor makes the fit coarser than 1e-4 of the reach (a reach below
    /// 1e-2) that is said as an inexact fit, unless the sweep's surfaces are <paramref name="exact"/> (review 2: planes,
    /// cylinders and tori from lines and arcs, whose fit has no error). With the tolerance applied, for the report.
    /// </summary>
    public static (SweepOptions Options, AppliedTolerance Applied) Fitted(SweepOptions kernel, double reach, double part, double extent, bool exact = false, double? given = null)
    {
        if (given is { } asked)
            return (kernel with { Tolerance = asked }, AppliedTolerance.Given(asked));
        var applied = ToleranceSizes.Applied(null, ModelingTolerances.Current.Sweep, "sweep", reach, part, extent, state: false);
        double tolerance = applied.Value, wanted = ModelingTolerances.Current.Sweep.FeatureFactor * reach;
        if (reach > 0 && double.IsFinite(reach) && tolerance > Said * reach && !exact)
            WarningLog.Raise(Diagnostic.Warning(GeometryDiagnostics.ConversionInexact, Text($"The sections reach only {reach:G6} from the path, so the sweep's surfaces are fitted to {tolerance:G3}, the least a sweep is fitted to, which is {tolerance / reach:G3} of the reach, coarser than the 1e-5 of it a larger sweep is fitted to: its volume may be off by about {2 * tolerance / reach:G3} of itself. Give ModelSweepOptions.Tolerance to fit it more closely."))
                .WithValue("largest", tolerance).WithValue("tolerance", wanted));
        return (kernel with { Tolerance = tolerance }, applied);
    }

    /// <summary>The report of a sweep of nothing: its tolerance the one given, or the rule's floor (nothing was fitted, so
    /// nothing sized it; review of TOL, F5), never a tolerance of 0.</summary>
    public static SweepReport Nothing(ModelSweepOptions options) =>
        new(options.Frame, Angle.FromRadians(0), null, 0, double.PositiveInfinity, 0, 0, Point3D.Origin, [], Angle.FromRadians(0), Point3D.Origin)
        {
            AppliedTolerance = options.Tolerance is { } given ? AppliedTolerance.Given(given) : ModelingTolerances.Current.Sweep.Apply(0),
        };

    /// <summary>
    /// What a sweep of <paramref name="profiles"/> along <paramref name="path"/> will meet, or the layer's refusal where it
    /// would be wrong.
    /// </summary>
    public static SweepReport Measured(IReadOnlyList<Shape> profiles, Wire path, ModelSweepOptions options, SweepOptions kernel) =>
        Measured(profiles, path, options, kernel, out _, out _);

    /// <summary>As <see cref="Measured(IReadOnlyList{Shape}, Wire, ModelSweepOptions, SweepOptions)"/>, with the sections'
    /// reach from the path, <paramref name="reach"/>, and the kernel's measure.</summary>
    public static SweepReport Measured(IReadOnlyList<Shape> profiles, Wire path, ModelSweepOptions options, SweepOptions kernel,
                                       out double reach, out SweepMeasure measure)
    {
        if (options.Frame is ModelSweepFrame.UpFrame up)
            UpAcrossPath(path, up.Direction);
        Reversals(path);
        // The measure lays the sweep's own laws, so where it fails the sweep would: said as the sweep's failure
        measure = Failures.Get(Sweeps.Measure(profiles, path, kernel), () => "sweep");
        reach = measure.Reach;
        var corners = Corners(measure, options.Corners);
        var bend = measure.Tightest;
        // An up direction the path runs along is said first: there the tilted section's bend can't be proved either, and
        // the direction is the cause
        if (options.Frame is ModelSweepFrame.UpFrame && measure.UpClearance is { } clearance && clearance.Radians < UpAlongPath)
            throw Refusal(ModelingDiagnostics.SweepUpAlongPath, Text(clearance.Radians > 0
                ? (FormattableString)$"The up direction may come within {clearance.Degrees:G3}° of the path's tangent (a bound from the path's curvature between the points checked), where it can't say how the section turns. Give a direction across the path, or ModelSweepFrame.MinimalTwist."
                : $"The up direction couldn't be shown to stay clear of the path's tangent: the path bends too much between the points checked to tell, and where the direction runs along the path it can't say how the section turns. Give a direction across the path, or ModelSweepFrame.MinimalTwist."), []);
        // Kerf (decision 92701): a section reaching the centre, not past it, pinches the sweep there and builds
        if ((bend.Ratio >= 1 && !bend.Touches) || !bend.Proven)
            throw Refusal(ModelingDiagnostics.SweepTooTight, Text(bend.Proven
                ? (FormattableString)$"The section reaches {bend.Extent:G6} towards the centre of a bend of the path of radius {bend.Radius:G6}, {bend.Abscissa:G6} along it, at ({bend.Point.X:G6}, {bend.Point.Y:G6}, {bend.Point.Z:G6}): past the centre, so the sweep would fold back through itself. Make the section smaller there, or the bend gentler."
                : $"That the section stays inside the bends of the path couldn't be proved: near ({bend.Point.X:G6}, {bend.Point.Y:G6}, {bend.Point.Z:G6}), {bend.Abscissa:G6} along it, where its radius is {bend.Radius:G6}, the section may reach {bend.Extent:G6} towards the centre. Make the section smaller there, or the bend gentler."),
                [("radius", bend.Radius), ("extent", bend.Extent), ("at", bend.Abscissa), ("x", bend.Point.X), ("y", bend.Point.Y), ("z", bend.Point.Z)]);
        if (measure.RailPass is { } pass)
            SweepThroughChecks.RailPasses(pass);
        return new SweepReport(options.Frame, measure.LargestTwist,
                               measure.ClosingTwist, bend.Ratio, bend.Radius, bend.Extent, bend.Abscissa,
                               bend.Point, corners, measure.LargestTilt, measure.TiltPoint);
    }

    /// <summary>
    /// Says where the frame leans the section off square to the path: under an up direction, where the path's slope against it
    /// changes, and along a rail, where the rail's paired point lies ahead or behind (kernel decision 83204). Not where the
    /// section was drawn as far off square at the path's start, <paramref name="drawn"/>, which is said by itself (decision
    /// 83502): the one lean would be said twice.
    /// </summary>
    public static void Tilts(SweepReport report, ModelSweepOptions options, int sections, Angle drawn)
    {
        var (tilt, at) = (report.LargestTilt, report.TiltPoint);
        if (tilt.Radians <= drawn.Radians + TiltSaid.Radians)
            return;
        // The tilt is measured from square at the start
        string from = drawn.Radians > 0 ? ", had it started square to it" : "";
        if (options.Frame is ModelSweepFrame.UpFrame)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.SweepTilted, Text($"The section tilts {tilt.Degrees:G4}° off square to the path at ({at.X:G6}, {at.Y:G6}, {at.Z:G6}){from}: the up direction keeps the attitude it starts with where the path's slope against it changes, so the sweep holds less than the section's area times the path's length. Use ModelSweepFrame.MinimalTwist to keep it square."))
                .WithValue("degrees", tilt.Degrees).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z));
        // Through several sections, each given with its own attitude, it is measured against theirs (SweepThroughChecks)
        else if (options is { Frame: ModelSweepFrame.RailFrame } && !(options.Multisection && sections > 1))
            SweepThroughChecks.RailLeans(tilt, at, from.Length > 0 ? from : ", placed square to it where it starts");
    }

    // The corners: refused unless a rule was asked, a turn back on itself always, and two whose trims overlap along an edge
    private static ImmutableArray<SweepCornerReport> Corners(SweepMeasure measure, SweepCorners rule)
    {
        double least = Constants.AngularTolerance.Radians;
        var corners = ImmutableArray.CreateBuilder<SweepCornerReport>();
        foreach (var join in measure.Joins.Where(j => j.Turn.Radians > least))
        {
            double degrees = join.Turn.Degrees;
            if (join.Turn.Radians >= Math.PI * (1 - 1e-9))
                throw Refusal(ModelingDiagnostics.SweepCorner, Text($"The path turns back on itself at join {join.Index}, at ({join.Point.X:G6}, {join.Point.Y:G6}, {join.Point.Z:G6}): no section can turn that corner."),
                              [("join", join.Index), ("angle", degrees)]);
            if (rule == SweepCorners.Refuse)
                throw Refusal(ModelingDiagnostics.SweepCorner, Text($"The path has a corner at join {join.Index}, at ({join.Point.X:G6}, {join.Point.Y:G6}, {join.Point.Z:G6}), where it turns by {degrees:G6}°. Choose what the sweep does there with Corners = SweepCorners.Round or SweepCorners.Mitered, or round the path's corner."),
                              [("join", join.Index), ("angle", degrees)]);
            corners.Add(new SweepCornerReport(join.Index, join.Point, join.Turn, rule));
        }

        // Each corner trims the inside of the edges either side of it by the section's reach inside the turn times the
        // tangent of half its angle; an edge trimmed from both ends by more than its length leaves the sweep crossing itself
        int edges = measure.EdgeLengths.Length;
        var trims = new double[edges];
        foreach (var join in measure.Joins.Where(j => j.Turn.Radians > least))
        {
            double half = Math.Tan(join.Turn.Radians / 2);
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
