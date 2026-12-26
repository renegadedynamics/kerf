using System.Collections.Immutable;
using System.Globalization;
using System.Text.RegularExpressions;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A sweep's path cut at the corners inside its edges (kernel decision 84606): a spline whose tangent turns at a knot, as
/// legs joined into one curve have (a <see cref="ProjectedCurve"/> of several, an imported or a joined edge). Cut there, the
/// corner is a join, and <see cref="SweepCorners"/> says what is done at it as between two edges.
/// </summary>
/// <param name="Path">The path, each such edge in its pieces and every other edge as given.</param>
/// <param name="Given">For each edge of <paramref name="Path"/>, the index of the edge given that it is or is a piece of.</param>
/// <param name="Corners">The corners cut at, in order along the path: the edge given, the point, and the turn.</param>
internal sealed partial record PathCorners(Wire Path, ImmutableArray<int> Given, ImmutableArray<(int Edge, Point3D Point, Angle Turn)> Corners)
{
    /// <summary>Where corners are to be refused, one inside an edge no sharper than this (5.7°) is swept through before it is
    /// refused: the sweep then strays from the legs carried on to the mitre by about half the turn's square, 5e-3, of the
    /// section's reach, and says so past its tolerance.</summary>
    public static readonly Angle Overlooked = Angle.FromRadians(0.1);

    /// <summary>Where they are to be mitred or rounded, one no sharper than this (10.3°) beside a curved leg is swept through before
    /// it is cut, up to 1.6e-2 of the reach: in a chain two curved sides that near to each other are seldom cut, and looking costs 10 times the sweep and more.</summary>
    public static readonly Angle Smoothed = Angle.FromRadians(0.18);

    /// <summary>
    /// Whether a path's slight corners are cut before it is swept through them, all of them lying between straight legs: where
    /// cutting is exact and mostly quick, and smoothing them over would show. Else the path is swept through them first.
    /// <list type="bullet">
    /// <item>With a sharp corner too, yes: that one is cut anyway, and best between legs that aren't fitted.</item>
    /// <item>Flat sides, and cylinders for a mitre, are cut at once at any turn: yes, where a corner would be smoothed by more than the tolerance.</item>
    /// <item>The rounded corner of a cylinder or another curved side: yes, where every corner turns by a degree or more, or one
    /// by three. A corner under a degree takes 0.1 to 0.8 s, where the sweep takes 0.05, and nearly half fail; so a path with one is swept through,
    /// unless that smooths another over by 1.4e-3 of the reach or more.</item>
    /// <item>An ellipse's or a spline's mitre: no. Of ellipses' mitres of up to 10° 5 of 84 came out.</item>
    /// </list>
    /// </summary>
    public static bool CutFirst(IReadOnlyList<Shape> sections, Wire path, IReadOnlyList<Angle> turns, ModelSweepOptions options)
    {
        if (turns.Any(t => t > Smoothed))
            return true;
        var kinds = sections.SelectMany(s => s.Edges()).Select(e => e.GeometryKind).ToHashSet();
        bool mitred = options.Corners == SweepCorners.Mitered;
        if (kinds.IsSubsetOf([GeometryKind.Line]) || mitred && kinds.IsSubsetOf([GeometryKind.Line, GeometryKind.Circle]))
            return turns.Max() > Unseen(sections, path, options.Tolerance);
        return !mitred && (turns.Min().Degrees >= 1 || turns.Max().Degrees >= 3);
    }

    // The sharpest corner that sweeping through smooths over by no more than the tolerance: by about half the turn's square of
    // the sections' reach, and half as much again for what the kernel adds to what it measures before it says it
    private static Angle Unseen(IReadOnlyList<Shape> sections, Wire path, double? tolerance)
    {
        double reach = 0;
        foreach (var section in sections.Where(s => !s.IsEmpty))
        {
            if (!Kerf.Measurement.MeasureOperations.Bounds(section, false).TryGetValue(out var box) || box.IsEmpty || box.IsInfinite)
                continue;
            var (from, to) = (box.Minimum, box.Maximum);
            foreach (double x in new[] { from.X, to.X })
                foreach (double y in new[] { from.Y, to.Y })
                    foreach (double z in new[] { from.Z, to.Z })
                        reach = Math.Max(reach, path.DistanceTo(new Point3D(x, y, z)));
        }

        if (!(reach > 0))
            return Angle.FromRadians(0);
        var (part, extent) = ToleranceSizes.Of([.. sections, path]);
        double allowed = tolerance ?? ModelingTolerances.Current.Sweep.Apply(reach, part, extent).Value;
        return Angle.FromRadians(Math.Min(Math.Sqrt(2 * allowed / (1.5 * reach)), Smoothed.Radians));
    }

    /// <summary>The turns of the corners inside the path's edges, past the sweep's own corner angle, and whether each lies between
    /// two straight legs; empty for all but a few paths, which are swept as given.</summary>
    public static ImmutableArray<(Angle Turn, bool Straight)> Of(Wire path) =>
        path.IsEmpty ? [] : [.. path.Edges().SelectMany(Inside).Select(c => (c.Turn, c.Straight))];

    /// <summary>The path cut at those corners inside its edges that are asked for; null where none is.</summary>
    public static PathCorners? Split(Wire path, Func<(Angle Turn, bool Straight), bool> asked)
    {
        var edges = path.OrderedEdges().ValueOrFailure();
        var pieces = new List<Edge>();
        var given = ImmutableArray.CreateBuilder<int>();
        var corners = ImmutableArray.CreateBuilder<(int, Point3D, Angle)>();
        for (int i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var inside = Inside(edge).FindAll(c => asked((c.Turn, c.Straight)));
            if (inside.Count == 0)
            {
                pieces.Add(edge);
                given.Add(i);
                continue;
            }

            edge.TryGetCurve(out var curve, out var range);
            var spline = SplineOf(curve)!;
            double[] cuts = [range.Minimum, .. inside.Select(c => c.At), range.Maximum];
            // Each piece its own curve, whose ends have one tangent
            List<Edge> own = [.. cuts.Zip(cuts.Skip(1), (from, to) => (from, to)).Select(piece =>
            {
                var part = spline.Segmented(piece.from, piece.to);
                return Failures.Get(Straight(part) is var (start, end) ? ShapeFactory.Line(edge.IsForward ? start : end, edge.IsForward ? end : start)
                                        : Edge.FromCurve(edge.IsForward ? part : part.Reversed()), () => "the path cut at the corner inside its edge");
            })];
            if (!edge.IsForward)
            {
                own.Reverse();
                inside.Reverse();
            }

            pieces.AddRange(own);
            given.AddRange(own.Select(_ => i));
            corners.AddRange(inside.Select(c => (i, spline.Evaluate(c.At), c.Turn)));
        }

        if (corners.Count == 0)
            return null;
        return new PathCorners(WireExtensions.MakeWire(pieces), given.ToImmutable(), corners.ToImmutable());
    }

    /// <summary>The report with its corners' joins as the path given has them: a corner inside an edge has that edge's index.</summary>
    public SweepReport Named(SweepReport report) =>
        report with { Corners = [.. report.Corners.Select(c => c with { Join = Given[c.Join] })] };

    /// <summary>The failure of the cut path said of the path given: its edges and joins, and the corners it was cut at.</summary>
    public ModelingException Named(ModelingException failed)
    {
        string at = string.Join(", ", Corners.Select(c => string.Create(CultureInfo.InvariantCulture,
            $"({c.Point.X:G6}, {c.Point.Y:G6}, {c.Point.Z:G6}), where edge {c.Edge} turns by {c.Turn.Degrees:G6}°")));
        string where = $" The path has {(Corners.Length == 1 ? "a corner" : "corners")} inside its edges, at {at}: it was swept cut there, as if its pieces were edges.";
        return Failures.Failed([.. failed.Diagnostics.Select(d => d.IsError ? Named(d, where) : d)], failed);
    }

    private Diagnostic Named(Diagnostic error, string where)
    {
        string message = Joins().Replace(error.Message, m => int.Parse(m.Groups[1].ValueSpan, CultureInfo.InvariantCulture) is var join && join < Given.Length
            ? Given[join] == Given[(join + 1) % Given.Length] ? $"the join inside edge {Given[join]}" : $"join {Given[join]}" : m.Value);
        message = Edges().Replace(message, m => int.Parse(m.Groups[1].ValueSpan, CultureInfo.InvariantCulture) is var edge && edge < Given.Length
            ? $"the path's edge {Given[edge]}" : m.Value);
        error = error with { Message = message + where };
        foreach (string name in new[] { "join", "edge" })
            if (error.TryGetValue(name, out double index) && index >= 0 && index < Given.Length)
                error = error.WithValue(name, Given[(int)index]);
        return error;
    }

    [GeneratedRegex(@"\bjoin (\d+)")]
    private static partial Regex Joins();

    [GeneratedRegex(@"\bthe path's edge (\d+)")]
    private static partial Regex Edges();

    // The ends of a piece that is a straight line, or null: a leg drawn as a line is swept as one, exactly, whose mitres are
    // planes. A spline lies within its poles' hull, so it strays from the line by no more than they do
    private static (Point3D Start, Point3D End)? Straight(BSplineCurve3D piece)
    {
        var poles = piece.ControlPoints;
        var (start, along) = (poles[0], poles[^1] - poles[0]);
        double length = along.Magnitude;
        if (!(length > Tolerances.Linear))
            return null;
        along /= length;
        double reached = 0;
        foreach (var pole in poles)
        {
            double at = (pole - start).Dot(along);
            // Off the line, or back along it
            if ((pole - start - along * at).Magnitude > Tolerances.Linear || at < reached - Tolerances.Linear)
                return null;
            reached = Math.Max(reached, at);
        }

        return (start, poles[^1]);
    }

    private static BSplineCurve3D? SplineOf(Curve3D? curve)
    {
        while (curve is TrimmedCurve3D trimmed)
            curve = trimmed.BasisCurve;
        return curve as BSplineCurve3D;
    }

    // The knots inside the edge's range where its tangent turns by more than the sweep's corner angle, by parameter. Only a
    // knot as many times over as the degree can break the tangent. Its two tangents are read from the poles of the spans
    // either side: the way to the first pole apart from the knot's point is the tangent's limit there, without a difference
    private static List<(double At, Angle Turn, bool Straight)> Inside(Edge edge)
    {
        var found = new List<(double, Angle, bool)>();
        if (edge.IsEmpty || !edge.TryGetCurve(out var curve, out var range) || SplineOf(curve) is not { } spline)
            return found;
        var (knots, times) = (spline.Knots, spline.Multiplicities);
        double period = spline.IsPeriodic ? spline.LastParameter - spline.FirstParameter : 0;
        // A periodic curve's last knot is its first
        int count = spline.IsPeriodic ? knots.Count - 1 : knots.Count;
        for (int k = 0; k < count; k++)
        {
            if (times[k] < spline.Degree || (!spline.IsPeriodic && (k == 0 || k == count - 1)))
                continue;
            double first = period > 0 ? knots[k] + period * Math.Ceiling((range.Minimum - knots[k]) / period) : knots[k];
            for (double at = first; at < range.Maximum - Tolerances.Parametric; at += period)
            {
                if (at > range.Minimum + Tolerances.Parametric && Turn(at, Before(k), After(k)) is { } turn && turn.Turn.Radians > Constants.AngularTolerance.Radians)
                    found.Add((at, turn.Turn, turn.Straight));
                if (period == 0)
                    break;
            }
        }

        found.Sort((a, b) => a.Item1.CompareTo(b.Item1));
        return found;

        double Before(int k) => k > 0 ? knots[k] - knots[k - 1] : knots[^1] - knots[^2];
        double After(int k) => knots[k + 1] - knots[k];

        // Straight is whether the spans either side of the corner both are
        (Angle Turn, bool Straight)? Turn(double at, double before, double after)
        {
            var into = spline.Segmented(Math.Max(at - before, spline.IsPeriodic ? double.NegativeInfinity : spline.FirstParameter), at);
            var on = spline.Segmented(at, at + after);
            return Way(into.ControlPoints.Reverse()) is { } back && Way(on.ControlPoints) is { } ahead
                ? (Angle.FromRadians(Math.Atan2(ahead.Cross(-back).Magnitude, ahead.Dot(-back))), Straight(into) is not null && Straight(on) is not null) : null;
        }

        static Vector3D? Way(IEnumerable<Point3D> poles)
        {
            var from = poles.First();
            foreach (var pole in poles)
                if ((pole - from).Magnitude > Tolerances.Linear)
                    return pole - from;
            return null;
        }
    }
}
