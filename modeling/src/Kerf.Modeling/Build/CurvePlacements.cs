using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// Placements along a curve, by their count or their spacing, turned to follow it or not: a pattern is these and one Boolean of what is
/// placed at them.
/// </summary>
/// <remarks>
/// <para>Distances are along the curve, not across its bends. An open curve's placements start at its start; with a count they end at its
/// end. A closed curve's go round it once, the first not repeated at the end.</para>
/// <para>Turned placements have X along the curve and Z along the normal of the plane it lies in, on the side of the curve's own placement's Z
/// (or +Z), or as near as can be to the <c>up</c> given. At a corner, X is along one of the two sides that meet there.</para>
/// </remarks>
public sealed class CurvePlacements : PlacementList
{
    private CurvePlacements(IEnumerable<Placement> placements, double spacing, double length) : base(placements) => (Spacing, Length) = (spacing, length);

    /// <summary>The distance along the curve from each placement to the next; 0 for a single one. Round a closed curve spaced
    /// by <see cref="BySpacing"/>, from the last to the first is this or more.</summary>
    public double Spacing { get; }

    /// <summary>The curve's length.</summary>
    public double Length { get; }

    /// <summary><paramref name="count"/> placements evenly along a curve: from end to end of an open one, or round a closed one.</summary>
    /// <param name="path">An edge, or a wire or other joined curve.</param>
    /// <param name="count">How many; one is at the start.</param>
    /// <param name="rotate">Turn each to the curve; false leaves them unturned, as at the origin.</param>
    /// <param name="endpoint">Whether an open curve's last placement is at its end (the default) or one step short of it.</param>
    /// <param name="up">Which way Z points, near enough; null for the normal of the curve's plane, which a curve in no plane needs.</param>
    /// <returns>The placements, or a failure: <see cref="ModelingDiagnostics.PatternFailed"/> for a curve in no plane with no
    /// <paramref name="up"/>, or an <paramref name="up"/> along the curve at a placement, saying where.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    /// <exception cref="ArgumentException">The count is less than one or more than <see cref="PlacementList.MaxCount"/>, or the path is empty or in pieces.</exception>
    public static Result<CurvePlacements> ByCount(IShape1D path, int count, bool rotate = true, bool endpoint = true, Vector3D? up = null)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        if (count < 1)
            throw new LayerArgumentException($"At least 1 elements required, requested {count}", nameof(count));
        CheckCount(count);
        return Failures.Try(() =>
        {
            var wire = Path(path, out var length, out var closed);
            var step = count == 1 ? 0 : length / (closed || !endpoint ? count : count - 1);
            return Along(path, wire, count, step, length, rotate, up);
        });
    }

    /// <summary>
    /// Placements <paramref name="spacing"/> apart along a curve from its start: <paramref name="count"/> of them, or as many as fit.
    /// </summary>
    /// <param name="path">An edge, or a wire or other joined curve.</param>
    /// <param name="spacing">The distance along the curve from each to the next.</param>
    /// <param name="count">How many; null for as many as fit. Round a closed curve, the last is also at least the spacing from the first.</param>
    /// <param name="rotate">Turn each to the curve; false leaves them unturned, as at the origin.</param>
    /// <param name="up">Which way Z points, near enough; null for the normal of the curve's plane, which a curve in no plane needs.</param>
    /// <returns>The placements, or a failure: <see cref="ModelingDiagnostics.PatternFailed"/> where the count doesn't fit, with the largest
    /// spacing at which it does as its <see cref="DiagnosticValue.Limit"/>, or for the reasons <see cref="ByCount"/> gives.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    /// <exception cref="ArgumentException">The count is less than one, or the placements would be more than <see cref="PlacementList.MaxCount"/>, or the path is empty
    /// or in pieces.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The spacing isn't finite and more than zero.</exception>
    public static Result<CurvePlacements> BySpacing(IShape1D path, double spacing, int? count = null, bool rotate = true, Vector3D? up = null)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        if (!(double.IsFinite(spacing) && spacing > 0))
            throw new LayerArgumentOutOfRangeException(nameof(spacing), spacing, "A pattern's spacing must be finite and more than zero.");
        if (count < 1)
            throw new LayerArgumentException($"At least 1 elements required, requested {count}", nameof(count));
        return Failures.Try(() =>
        {
            var wire = Path(path, out var length, out var closed);
            // A spacing that divides the length to rounding fits its whole number of times
            var steps = Math.Floor(length / spacing * (1 + 1e-9));
            var most = Math.Max(1, closed ? steps : steps + 1);
            if (count is null || count <= most)
            {
                CheckCount((long)Math.Min(count ?? most, 1e18));
                return Along(path, wire, count ?? (int)most, spacing, length, rotate, up);
            }
            var largest = length / (closed ? count.Value : count.Value - 1);
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PatternFailed, string.Create(CultureInfo.InvariantCulture,
                $"{count} placements {spacing:G6} apart don't fit along the curve, {length:G6} long{(closed ? " round" : "")}: {most} do, or {count} at {Formatting.Number(largest)} apart or less."))
                .WithShapes([path.AsShape()]).WithValue(DiagnosticValue.Limit, largest)]);
        });
    }

    private static Wire Path(IShape1D path, out double length, out bool closed)
    {
        var edges = path.AsShape().Edges().Where(e => !e.IsEmpty).ToList();
        if (edges.Count == 0)
            throw new LayerArgumentException("The curve to place along is empty.", nameof(path));
        var wire = TopoUtil.AsWire(path);
        length = wire.Length;
        // Closed where its ends meet, whether or not they share a vertex: a placement at each would be the same one twice
        closed = wire.IsClosed || wire.PositionAt(0).DistanceTo(wire.PositionAt(1)) <= Math.Max(1e-7, 1e-10 * length);
        return wire;
    }

    private static CurvePlacements Along(IShape1D path, Wire wire, int count, double step, double length, bool rotate, Vector3D? up)
    {
        Vector3D? normal = null;
        if (rotate)
            normal = up is { } given
                ? given.Magnitude > 0 && double.IsFinite(given.Magnitude) ? given.Normalized() : throw new LayerArgumentException("The up direction has no length.", nameof(up))
                : Normal(path, wire);
        var placements = new List<Placement>(count);
        for (int i = 0; i < count; i++)
        {
            var at = Math.Min(i * step, length);
            var point = wire.PositionAt(at, PositionMode.Length);
            if (normal is not { } z)
            {
                placements.Add(Placement.At(point));
                continue;
            }
            var tangent = wire.TangentAt(at, PositionMode.Length);
            var across = z - tangent * z.Dot(tangent);
            if (across.Magnitude < 1e-6)
                throw Failures.Expected(ModelingDiagnostics.PatternFailed, $"The curve runs along the up direction at {Formatting.Point(point)}, placement {i + 1}, so which way that "
                                        + "placement turns isn't told: give another up.", shapes: wire);
            placements.Add(Placement.FromFrame(Frame3D.At(point, tangent, across)));
        }
        return new CurvePlacements(placements, step, length);
    }

    // The normal of the curve's plane, on the side of its own placement's Z, or of +Z; a straight curve's is that Z itself, or square to the line
    private static Vector3D Normal(IShape1D path, Wire wire)
    {
        Vector3D[] references = [path.Placement.Frame.ZDirection.ToVector(), wire.Edges()[0].Placement.Frame.ZDirection.ToVector(), new Vector3D(0, 0, 1)];
        var (start, tangent) = (wire.PositionAt(0), wire.TangentAt(0.0));
        if (wire.Edges().All(e => e.GeometryKind == GeometryKind.Line && (e.PositionAt(0) - start).Cross(tangent).Magnitude <= 1e-7 && (e.PositionAt(1) - start).Cross(tangent).Magnitude <= 1e-7))
        {
            foreach (var reference in references)
                if (Math.Abs(reference.Dot(tangent)) < 1 - 1e-9)
                    return reference;
            return Frame3D.At(start, zDirection: tangent).XDirection.ToVector();
        }
        if (wire.CommonPlane() is not { } plane)
            throw Failures.Expected(ModelingDiagnostics.PatternFailed, "The curve lies in no plane, so which way its placements turn about it isn't told: give an up direction, "
                                    + "or ask for them unturned.", shapes: wire);
        var normal = plane.ZDirection.ToVector();
        foreach (var reference in references)
            if (Math.Abs(normal.Dot(reference)) > 1e-6)
                return normal * Math.Sign(normal.Dot(reference));
        return normal;
    }
}
