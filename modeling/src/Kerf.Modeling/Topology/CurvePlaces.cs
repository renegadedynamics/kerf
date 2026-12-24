using System.Globalization;

namespace Kerf.Modeling;

/// <summary>A place where a curve passes a point: the edge it is on, by its index along the curve, and how far along.</summary>
/// <param name="Edge">The edge's index in the edges walked.</param>
/// <param name="Share">The share of that edge's length, as the edge runs.</param>
/// <param name="Position">The share of the whole length, as the curve runs.</param>
internal readonly record struct CurvePlace(int Edge, double Share, double Position);

/// <summary>
/// The places where an edge or a wire passes a point (decision 73002): one nearly always, but more on the seam of a face that
/// closes on itself, which its outline runs along twice, and where a curve crosses or touches itself. A corner is one place,
/// though two edges meet there, and so is a closed curve's start, which is its end too.
/// </summary>
internal static class CurvePlaces
{
    // The curve passes a point as near as its nearest place to within this: what a length along a curve is found to
    internal const double Hair = 1e-9;

    /// <summary>
    /// The places along the edges, which run one after another as given, in order: each by the first edge there (a corner's
    /// earlier edge; a closed curve's start, by its first). Degenerate edges have no length and no direction, and are passed
    /// over.
    /// </summary>
    /// <param name="edges">The edges, each the way it runs along the curve.</param>
    /// <param name="closed">Whether the last edge ends where the first starts.</param>
    /// <param name="point">The point.</param>
    /// <param name="among">The edges to look at, if it is known that no other is near the point.</param>
    /// <returns>The places; or null where there is one, on the nearest edge (the first of those as near), which is then asked
    /// for its own parameter at the point.</returns>
    internal static IReadOnlyList<CurvePlace>? Several(IReadOnlyList<Edge> edges, bool closed, Point3D point, Func<Edge, bool>? among = null) =>
        Several(edges, closed, point, out _, among);

    /// <summary>As the other form, saying which edge is nearest (the first of those as near; -1 where all are degenerate).</summary>
    internal static IReadOnlyList<CurvePlace>? Several(IReadOnlyList<Edge> edges, bool closed, Point3D point, out int nearestEdge, Func<Edge, bool>? among = null)
    {
        nearestEdge = -1;
        var distances = new double[edges.Count];
        double nearest = double.PositiveInfinity;
        for (int i = 0; i < edges.Count; i++)
        {
            distances[i] = edges[i].IsDegenerate || (among is not null && !among(edges[i])) ? double.PositiveInfinity : edges[i].DistanceTo(point);
            if (distances[i] < nearest)
                (nearest, nearestEdge) = (distances[i], i);
        }
        // Off the curve the asker says so
        if (!(nearest <= Constants.Tolerance))
            return null;
        double within = nearest + Hair + 1e-14 * point.ToVector().Magnitude;
        var near = Enumerable.Range(0, edges.Count).Where(i => distances[i] <= within).ToList();
        if (near.Count == 1 && !MayPassTwice(edges[near[0]]))
            return null;

        var lengths = edges.Select(e => e.IsDegenerate ? 0.0 : e.Length).ToList();
        double total = lengths.Sum(), before = 0;
        var found = new List<(double At, int Edge, double Share)>();
        for (int i = 0, next = 0; next < near.Count; before += lengths[i++])
        {
            if (i != near[next])
                continue;
            next++;
            foreach (double share in Shares(edges[i], point, within))
                found.Add((before + share * lengths[i], i, share));
        }
        // Each run of places no further apart than the tolerance is one, and so is one across a closed curve's start
        found.Sort();
        var places = new List<CurvePlace>();
        double last = double.NegativeInfinity;
        foreach (var (at, edge, share) in found)
        {
            bool isNew = at - last > Constants.Tolerance;
            last = at;
            if (isNew && !(closed && places.Count > 0 && total - at <= Constants.Tolerance && places[0].Position * total <= Constants.Tolerance))
                places.Add(new CurvePlace(edge, share, at / total));
        }
        return places.Count > 1 ? places : null;
    }

    /// <summary>Whether the curve of an edge can cross itself: no line or conic does.</summary>
    internal static bool MayPassTwice(Edge edge) => edge.GeometryKind is GeometryKind.Bezier or GeometryKind.BSpline or GeometryKind.Offset or GeometryKind.Other;

    // The shares of the edge's length, as it runs, at which it passes the point
    private static IEnumerable<double> Shares(Edge edge, Point3D point, double within)
    {
        var curve = edge.AsCurve();
        var (first, last) = (curve.Range.Minimum, curve.Range.Maximum);
        double length = curve.Length;
        double Share(double parameter)
        {
            double share = Math.Clamp(curve.LengthBetween(first, Math.Clamp(parameter, first, last)) / length, 0, 1);
            return edge.IsForward ? share : 1 - share;
        }
        // Either end first, by its own point: a closed edge passes it at both
        bool atEnd = false;
        foreach (double end in (ReadOnlySpan<double>)[first, last])
            atEnd |= curve.Evaluate(end).DistanceTo(point) <= within;
        var shares = new List<double>();
        if (atEnd)
        {
            if (curve.Evaluate(first).DistanceTo(point) <= within)
                shares.Add(edge.IsForward ? 0 : 1);
            if (curve.Evaluate(last).DistanceTo(point) <= within)
                shares.Add(edge.IsForward ? 1 : 0);
        }
        if (!atEnd || MayPassTwice(edge))
        {
            // Every foot of the point on the curve within the edge (the distance to a shape gives one an edge)
            foreach (var foot in edge.TryGetCurve(out var placed, out _) ? placed.Project(point) : [])
            {
                double at = curve.IsPeriodic ? first + Numerics.FloorMod(foot.Parameter - first, curve.Period) : foot.Parameter;
                if (foot.Distance <= within && at >= first && at <= last)
                    shares.Add(Share(at));
            }
        }
        return shares;
    }

    /// <summary>The failure for a point given where the place matters and the curve passes it more than once.</summary>
    internal static ModelingException Ambiguous(Shape shape, Point3D point, IReadOnlyList<CurvePlace> places, string what) =>
        Failures.Expected(ModelingDiagnostics.NotMeasurable, string.Create(CultureInfo.InvariantCulture,
            $"The {(shape.IsEdge() ? "edge" : "wire")} passes the point {point.Describe()} {places.Count} times, at {string.Join(" and ", places.Select(p => p.Position.ToString("G6", CultureInfo.InvariantCulture)))} of its length, and {what} there differs: give the position as a number, not the point."),
            shapes: [shape]);
}
