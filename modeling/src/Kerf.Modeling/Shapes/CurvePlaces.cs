using System.Globalization;
using Kerf.Construction;
using Kerf.Measurement;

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
    // Two places as near the point as each other: what a length along a curve is found to
    private const double Hair = 1e-9;

    /// <summary>
    /// Whether two places next to each other along the curve, a way apart, are one: the curve stays by the point between them,
    /// or turns a corner there. A point beside a corner is within the tolerance of both its sides, up to 1e-6 / sin(angle) from
    /// it. Where the sides are at less than about 6° to each other (0.05 is the tangent of half of it) they are two passes, as
    /// they are at 0° by the tip of a cone, which the seam goes up to and comes back from.
    /// </summary>
    private static bool IsOnePlace(double way, Point3D a, Point3D b) =>
        way <= 2 * Constants.Tolerance || (way <= 20 * Constants.Tolerance && a.DistanceTo(b) >= 0.05 * way);

    internal static IReadOnlyList<CurvePlace>? Several(IReadOnlyList<Edge> edges, bool closed, Point3D point, DistanceResult? measured = null) =>
        Several(edges, closed, point, out _, measured);

    /// <summary>
    /// The places along the edges, which run one after another as given, in order. Each is a run of the curve that passes the
    /// point within <see cref="Constants.Tolerance"/>, which is how near a point must be to be taken as on the curve, and is
    /// given by its nearest part (a corner's earlier edge, where they are as near). Degenerate edges have no length and no
    /// direction, and are passed over.
    /// </summary>
    /// <param name="edges">The edges, each the way it runs along the curve.</param>
    /// <param name="closed">Whether the last edge ends where the first starts.</param>
    /// <param name="point">The point.</param>
    /// <param name="nearestEdge">The nearest edge (the first of those as near; -1 where all are degenerate).</param>
    /// <param name="measured">The distance from the point to the wire of the edges, where it is known: an edge it is reached on
    /// isn't measured again.</param>
    /// <returns>The places; or null where there is one, on the nearest edge, which is then asked for its own parameter at the
    /// point, and where the point isn't on the curve, which it then says.</returns>
    internal static IReadOnlyList<CurvePlace>? Several(IReadOnlyList<Edge> edges, bool closed, Point3D point, out int nearestEdge, DistanceResult? measured = null)
    {
        nearestEdge = -1;
        double within = Constants.Tolerance + 1e-14 * point.ToVector().Magnitude;
        // By edge, the parameters its distance to the point is reached at
        var near = new List<(int Edge, IReadOnlyList<double> At)>();
        if (edges.Count == 1 && !edges[0].IsDegenerate)
        {
            nearestEdge = 0;
            if (!MayPassTwice(edges[0]))
                return null;
            near.Add((0, []));
        }
        else
        {
            double nearest = measured?.Value ?? double.PositiveInfinity;
            var vertex = Vertex.VertexAt(point);
            // From the edge that may be nearest on, so that most are never measured
            var bounds = edges.Select(e => e.IsDegenerate ? double.PositiveInfinity : AtLeast(e, point)).ToArray();
            foreach (int i in Enumerable.Range(0, edges.Count).OrderBy(i => bounds[i]))
            {
                if (bounds[i] > Math.Max(nearest, within) || double.IsPositiveInfinity(bounds[i]))
                    break;
                List<double> at = [.. measured?.Solutions.Where(s => s.FeatureKindB == ClosestFeatureKind.Edge && s.FeatureB.IsSame(edges[i])).Select(s => s.ParametersB.X) ?? []];
                double least = at.Count > 0 ? measured!.Value : 0;
                if (at.Count == 0)
                {
                    var distance = Failures.Get(MeasureOperations.Distance(edges[i], vertex), () => "distance");
                    least = distance.Value;
                    at.AddRange(distance.Solutions.Select(s => s.FeatureKindA == ClosestFeatureKind.Edge ? s.ParametersA.X : NearerEnd(edges[i], point)));
                }
                if (least < nearest || nearestEdge < 0 || (least == nearest && i < nearestEdge))
                    (nearest, nearestEdge) = (least, i);
                if (least <= within)
                    near.Add((i, at));
            }
            near.Sort((a, b) => a.Edge.CompareTo(b.Edge));
            if (near.Count == 0 || (near.Count == 1 && !MayPassTwice(edges[near[0].Edge])))
                return null;
        }

        var parameters = near.Select(n => Parameters(edges[n.Edge], point, within, n.At)).ToList();
        if (near.Count == 1 && AreTogether(edges[near[0].Edge], point, parameters[0]))
            return null;
        if (near.Count == 2 && IsJoint(edges, closed, near[0].Edge, near[1].Edge, parameters[0], parameters[1]))
            return null;

        var lengths = edges.Select(e => e.IsDegenerate ? 0.0 : e.Length).ToList();
        double total = lengths.Sum(), before = 0;
        var found = new List<(double At, int Edge, double Share, Point3D Place)>();
        for (int i = 0, next = 0; next < near.Count; before += lengths[i++])
        {
            if (i != near[next].Edge)
                continue;
            foreach (var (share, place) in Shares(edges[i], parameters[next]))
                found.Add((before + share * lengths[i], i, share, place));
            next++;
        }
        found.Sort((a, b) => (a.At, a.Edge).CompareTo((b.At, b.Edge)));
        var runs = new List<List<(double At, int Edge, double Share, Point3D Place)>>();
        foreach (var one in found)
        {
            if (runs.Count == 0 || !IsOnePlace(one.At - runs[^1][^1].At, one.Place, runs[^1][^1].Place))
                runs.Add([]);
            runs[^1].Add(one);
        }
        // One run across a closed curve's start, closed at a vertex or by no more than the tolerance
        if (runs.Count > 1 && IsOnePlace(total - runs[^1][^1].At + runs[0][0].At, runs[0][0].Place, runs[^1][^1].Place)
            && (closed || edges.First(e => !e.IsDegenerate).StartPoint().DistanceTo(edges.Last(e => !e.IsDegenerate).EndPoint()) <= Constants.Tolerance))
        {
            runs[0].AddRange(runs[^1]);
            runs.RemoveAt(runs.Count - 1);
        }
        if (runs.Count < 2)
            return null;
        return [.. runs.Select(run =>
        {
            double least = run.Min(r => r.Place.DistanceTo(point));
            var (at, edge, share, _) = run.First(r => r.Place.DistanceTo(point) <= least + Hair);
            return new CurvePlace(edge, share, at / total);
        }).OrderBy(p => p.Position)];
    }

    /// <summary>Whether the curve of an edge can cross itself: no line or conic does.</summary>
    internal static bool MayPassTwice(Edge edge) => edge.GeometryKind is GeometryKind.Bezier or GeometryKind.BSpline or GeometryKind.Offset or GeometryKind.Other;

    /// <summary>A distance the edge is at least from the point, without measuring it: a line is measured outright, a spline is
    /// in the box of its poles, and every part of any other edge is within half its length of one of its ends.</summary>
    private static double AtLeast(Edge edge, Point3D point)
    {
        var curve = edge.AsCurve();
        Point3D a = curve.Evaluate(curve.Range.Minimum), b = curve.Evaluate(curve.Range.Maximum);
        double rounding = 1e-9 + 1e-12 * (point.ToVector().Magnitude + a.ToVector().Magnitude);
        if (edge.GeometryKind == GeometryKind.Line)
        {
            var way = b - a;
            double share = way.Dot(way) > 0 ? Math.Clamp((point - a).Dot(way) / way.Dot(way), 0, 1) : 0;
            return (point - (a + way * share)).Magnitude - rounding;
        }
        if (edge.GeometryKind is GeometryKind.BSpline or GeometryKind.Bezier && edge.TryGetCurve(out var placed, out _))
        {
            var poles = placed switch { BSplineCurve3D spline => spline.ControlPoints, BezierCurve3D bezier => bezier.ControlPoints, _ => [] };
            if (poles.Count > 0)
            {
                double Outside(Func<Point3D, double> of) => Math.Max(0, Math.Max(poles.Min(of) - of(point), of(point) - poles.Max(of)));
                double x = Outside(p => p.X), y = Outside(p => p.Y), z = Outside(p => p.Z);
                return Math.Sqrt(x * x + y * y + z * z) - rounding;
            }
        }
        return Math.Min(a.DistanceTo(point), b.DistanceTo(point)) - 0.5 * (1 + 1e-6) * edge.Length - rounding;
    }

    private static double NearerEnd(Edge edge, Point3D point)
    {
        var curve = edge.AsCurve();
        return curve.Evaluate(curve.Range.Minimum).DistanceTo(point) <= curve.Evaluate(curve.Range.Maximum).DistanceTo(point)
            ? curve.Range.Minimum : curve.Range.Maximum;
    }

    /// <summary>
    /// The parameters at which an edge passes the point. Those the distance was measured at always count: a projection near a
    /// circle's parameter 0 or π can be 1e-7 out, so an edge known to be near isn't left without a place by one.
    /// </summary>
    private static List<double> Parameters(Edge edge, Point3D point, double within, IReadOnlyList<double> measured)
    {
        var curve = edge.AsCurve();
        var (first, last) = (curve.Range.Minimum, curve.Range.Maximum);
        bool Passes(double at) => curve.Evaluate(at).DistanceTo(point) <= within;
        List<double> places = [.. measured.Select(at => Math.Clamp(at, first, last))];
        // A closed edge passes its start at both ends
        places.AddRange(new[] { first, last }.Where(Passes));
        // Every foot of the point on a curve that may pass it twice (the distance gives the nearest alone)
        if (MayPassTwice(edge) && edge.TryGetCurve(out var placed, out _))
            foreach (var foot in placed.Project(point))
            {
                double at = curve.IsPeriodic ? first + Numerics.FloorMod(foot.Parameter - first, curve.Period) : foot.Parameter;
                if (at >= first && at <= last && Passes(at))
                    places.Add(at);
            }
        return places;
    }

    /// <summary>Whether the parameters are one place to the last digits, as they nearly always are: no length need be measured.</summary>
    private static bool AreTogether(Edge edge, Point3D point, List<double> parameters)
    {
        if (parameters.Count < 2)
            return true;
        var curve = edge.AsCurve();
        double low = parameters.Min(), high = parameters.Max();
        return high - low <= 1e-6 * (curve.Range.Maximum - curve.Range.Minimum) && curve.Evaluate(0.5 * (low + high)).DistanceTo(point) <= 2 * Constants.Tolerance;
    }

    /// <summary>Whether two edges pass the point only where one ends and the other starts, which is one place: no length need be
    /// measured. Where this says no, the lengths decide.</summary>
    private static bool IsJoint(IReadOnlyList<Edge> edges, bool closed, int a, int b, List<double> onA, List<double> onB) =>
        (b == a + 1 && AreAtEnd(edges[a], onA, last: true) && AreAtEnd(edges[b], onB, last: false))
        || (closed && a == 0 && b == edges.Count - 1 && AreAtEnd(edges[b], onB, last: true) && AreAtEnd(edges[a], onA, last: false));

    /// <summary>Whether the parameters are an edge's last end, or its first, as it runs: to the last digits, and well within what
    /// <see cref="IsOnePlace"/> takes as one place.</summary>
    private static bool AreAtEnd(Edge edge, List<double> parameters, bool last)
    {
        var curve = edge.AsCurve();
        double end = edge.IsForward == last ? curve.Range.Maximum : curve.Range.Minimum;
        double beside = 1e-9 * (curve.Range.Maximum - curve.Range.Minimum);
        var place = curve.Evaluate(end);
        return parameters.TrueForAll(at => at == end || (Math.Abs(at - end) <= beside && curve.Evaluate(at).DistanceTo(place) <= 0.1 * Constants.Tolerance));
    }

    /// <summary>The shares of an edge's length, as it runs, at its parameters, and the points there.</summary>
    private static IEnumerable<(double Share, Point3D Place)> Shares(Edge edge, List<double> parameters)
    {
        var curve = edge.AsCurve();
        var (first, last) = (curve.Range.Minimum, curve.Range.Maximum);
        double length = curve.Length;
        foreach (double at in parameters)
        {
            double share = at == first ? 0 : at == last ? 1 : Math.Clamp(curve.LengthBetween(first, at) / length, 0, 1);
            yield return (edge.IsForward ? share : 1 - share, curve.Evaluate(at));
        }
    }

    /// <summary>The failure for a point given where the place matters and the curve passes it more than once.</summary>
    internal static ModelingException Ambiguous(Shape shape, Point3D point, IReadOnlyList<CurvePlace> places, string what) =>
        Failures.Expected(ModelingDiagnostics.NotMeasurable, string.Create(CultureInfo.InvariantCulture,
            $"The {(shape.IsEdge() ? "edge" : "wire")} passes the point {point.Describe()} {places.Count} times, at {string.Join(" and ", places.Select(p => p.Position.ToString("G6", CultureInfo.InvariantCulture)))} of its length, and {what} there differs: give the position as a number, not the point."),
            shapes: [shape]);
}
