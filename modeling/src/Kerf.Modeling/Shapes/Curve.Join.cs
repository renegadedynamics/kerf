using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A join between two edges of a curve that runs as one chain (<see cref="Curve.Joins"/>; decision 3415): where edge
/// <see cref="Index"/> ends and the next in the chain begins (for a closed chain's last join, the first).
/// </summary>
/// <param name="Index">The index, in the curve's <c>Edges()</c>, of the edge the join ends. For a curve made by
/// <see cref="Curve.Join"/> that is the element's index, and the join's; a curve holding a wire made from edges in any
/// order may list its edges in another order than the chain's, and the index is still into <c>Edges()</c>.</param>
/// <param name="Point">Where the two edges meet.</param>
/// <param name="Angle">How far the curve turns there, measured on the edges: 0° where the next edge runs straight on, up to
/// 180° where it turns right back.</param>
/// <param name="Smooth">Whether the turn is within <see cref="Constants.AngularTolerance"/>.</param>
public sealed record CurveJoin(int Index, Point3D Point, Angle Angle, bool Smooth);

public partial class Curve
{
    /// <summary>
    /// One curve of <paramref name="elements"/> (<see cref="Line"/>, <see cref="ThreePointArc"/>, <see cref="Spline"/>, any
    /// edge object) joined end to end in the order given, each starting where the one before ends; closed where the last
    /// ends where the first starts (decision 3415). Each join in <paramref name="smoothAt"/> (join i is where element i
    /// ends and element i + 1 starts; for a closed curve, join n − 1 is where the last meets the first) is made smooth: the
    /// splines either side of it share their tangent there, a run of splines joined smoothly taking the direction one spline
    /// through all their points and conditions would have, and a spline beside a fixed element (a line, an arc) taking that
    /// element's direction. Splines are rebuilt from their <see cref="Spline.Points"/> for that; nothing else changes.
    /// <see cref="Joins"/> reports every join's measured angle.
    /// </summary>
    /// <returns>
    /// The curve, one wire; or a failure: <see cref="ModelingDiagnostics.PathNotJoined"/> where an element doesn't start
    /// where the one before ends, within the larger of the two end vertices' tolerances, as <c>Wire.FromEdges</c> and
    /// Kerf's other wire-joining take them (1e-7 for curves Kerf makes; a gap of that or more is refused before
    /// building, values <c>join</c>, <c>distance</c> and <c>tolerance</c>; the
    /// message says if the element reversed would fit: elements are never reversed for you), where a closed element (a
    /// periodic spline) isn't alone, or where the closing join is asked smooth on a curve that doesn't close;
    /// <see cref="ModelingDiagnostics.JoinNotSmooth"/> where a smooth join is between two fixed elements that turn by more
    /// than <see cref="Constants.AngularTolerance"/>, or needs a spline changed by an operation since it was made (values
    /// <c>join</c> and <c>angle</c>); or a spline's own failure (<see cref="ModelingDiagnostics.SplineTangentsConflict"/>
    /// where a join's direction disagrees with a condition already at that point).
    /// </returns>
    /// <exception cref="ArgumentException">No elements, a null or empty one, or a join index outside 0 to n − 1.</exception>
    public static Result<Curve> Join(IEnumerable<BaseEdgeObject> elements, IEnumerable<int>? smoothAt = null)
    {
        LayerArgumentNullException.ThrowIfNull(elements);
        var list = elements.ToList();
        if (list.Count == 0)
            throw new LayerArgumentException("A curve is joined from at least one element.", nameof(elements));
        for (int i = 0; i < list.Count; i++)
            if (list[i] is null || list[i].IsEmpty)
                throw new LayerArgumentException($"Element {i} is null or empty.", nameof(elements));
        var smooth = new SortedSet<int>();
        foreach (int j in smoothAt ?? [])
        {
            if (j < 0 || j >= list.Count)
                throw new LayerArgumentException($"Join {j} isn't one of the curve's: they are 0 to {list.Count - 1} (the last only where it closes).", nameof(smoothAt));
            smooth.Add(j);
        }
        return Failures.Try(() => new Curve(() => CurveJoiner.Join(list, smooth)));
    }

    /// <summary>
    /// Each join of the curve's one chain of edges, in order (decision 3415): where each edge meets the next, and, where the
    /// chain closes, where the last meets the first; with how far the curve turns there, measured. A curve of one open edge
    /// has none. A sweep reads it to refuse sharp corners.
    /// </summary>
    /// <returns>The joins; or a failure, <see cref="ModelingDiagnostics.PathNotJoined"/>, where the curve isn't one chain
    /// (several wires, or edges that branch).</returns>
    /// <exception cref="InvalidOperationException">The curve is empty.</exception>
    public Result<ImmutableArray<CurveJoin>> Joins()
    {
        if (this.IsEmpty)
            throw new InvalidOperationException("An empty curve has no joins.");
        return Failures.Try(() => CurveJoiner.JoinsOf(this));
    }
}

/// <summary>How <see cref="Curve.Join"/> joins its elements and <see cref="Curve.Joins"/> measures them (decision 3415).</summary>
internal static class CurveJoiner
{
    internal static Shape Join(List<BaseEdgeObject> elements, SortedSet<int> smooth)
    {
        int n = elements.Count;
        var edges = elements.Select(e => e.Edge).ToArray();
        var starts = edges.Select(e => e.StartPoint()).ToArray();
        var ends = edges.Select(e => e.EndPoint()).ToArray();

        if (n > 1)
            for (int i = 0; i < n; i++)
                if (edges[i].IsClosed)
                    throw NotJoined(i, 0, $"Element {i} is closed (it starts where it ends), so it can't be joined to others; a closed element is a curve on its own.");
        // Ends meet where they are closer than the larger of their vertices' tolerances: the kernel's wire builder's test
        // (BRepLib_MakeWire), which Wire.FromEdges and Kerf's other wire-joining use
        static bool Meet(Vertex a, Vertex b) => a.Point.DistanceTo(b.Point) < Math.Max(a.Tolerance, b.Tolerance);
        for (int i = 0; i + 1 < n; i++)
        {
            if (!Meet(edges[i].LastVertex, edges[i + 1].FirstVertex))
            {
                double gap = ends[i].DistanceTo(starts[i + 1]);
                double tolerance = Math.Max(edges[i].LastVertex.Tolerance, edges[i + 1].FirstVertex.Tolerance);
                string hint = Meet(edges[i].LastVertex, edges[i + 1].LastVertex) ? $" Element {i + 1} reversed would start there."
                    : i == 0 && Meet(edges[i].FirstVertex, edges[i + 1].FirstVertex) ? $" Element {i} reversed would end there."
                    : "";
                throw NotJoined(i, gap, string.Create(CultureInfo.InvariantCulture,
                    $"Element {i + 1} starts {gap:G6} from where element {i} ends, not within their ends' tolerance, {tolerance:G3}; elements join end to start, in the order given.{hint}"),
                    tolerance);
            }
        }
        bool closed = n == 1 ? edges[0].IsClosed : Meet(edges[n - 1].LastVertex, edges[0].FirstVertex);
        if (smooth.Contains(n - 1) && !closed)
            throw NotJoined(n - 1, ends[n - 1].DistanceTo(starts[0]), string.Create(CultureInfo.InvariantCulture,
                $"Join {n - 1} would be where the last element meets the first, but the curve doesn't close: its ends are {ends[n - 1].DistanceTo(starts[0]):G6} apart."));

        // Splines that can be rebuilt (their points still describe them, placed); the rest are fixed
        var points = new ImmutableArray<SplinePoint>?[n];
        bool[] stale = new bool[n];
        for (int i = 0; i < n; i++)
            if (elements[i] is Spline { IsPeriodic: false } spline)
            {
                points[i] = spline.PointsHere();
                stale[i] = points[i] is null;
            }

        int Next(int i) => (i + 1) % n;
        bool IsSpline(int i) => points[i] is not null;
        bool SmoothJoin(int j) => smooth.Contains(j) && (j < n - 1 || closed);

        var rebuilt = new ImmutableArray<SplinePoint>?[n];

        // Fixed–fixed smooth joins must already be smooth
        for (int j = 0; j < n; j++)
        {
            if (!SmoothJoin(j) || IsSpline(j) || IsSpline(Next(j)))
                continue;
            double angle = SplineBuilder.AngleBetween(edges[j].TangentAt(1), edges[Next(j)].TangentAt(0));
            if (angle > Constants.AngularTolerance.Radians)
            {
                int changed = stale[j] ? j : stale[Next(j)] ? Next(j) : -1;
                string why = changed >= 0
                    ? $"element {changed} is a spline changed by an operation since it was made, so its points no longer describe it and it can't be bent to fit"
                    : "neither element is a spline that could be bent to fit";
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.JoinNotSmooth, string.Create(CultureInfo.InvariantCulture,
                        $"Join {j} can't be made smooth: the curve turns {angle * 180 / Math.PI:G6}° there, and {why}."))
                    .WithValue("join", j).WithValue("angle", angle)]);
            }
        }

        // Runs of splines joined smoothly, each made as one spline first for the directions at its joins
        var inRun = new bool[n];
        for (int first = 0; first < n; first++)
        {
            if (!IsSpline(first) || inRun[first])
                continue;
            // Walk back to the run's start (a closed chain may wrap)
            int start = first;
            int guard = 0;
            while (SmoothJoin((start - 1 + n) % n) && IsSpline((start - 1 + n) % n) && guard++ < n)
            {
                start = (start - 1 + n) % n;
                if (start == first)
                    break;
            }
            var run = new List<int> { start };
            bool whole = false;
            while (SmoothJoin(run[^1]) && IsSpline(Next(run[^1])))
            {
                if (Next(run[^1]) == start)
                {
                    whole = true;
                    break;
                }
                run.Add(Next(run[^1]));
            }
            foreach (int i in run)
                inRun[i] = true;
            Bend(run, whole);
        }

        void Bend(List<int> run, bool whole)
        {
            // The conditions the neighbours outside the run give its ends
            Vector3D? before = null, after = null;
            int head = run[0], tail = run[^1];
            if (!whole)
            {
                int prev = (head - 1 + n) % n;
                if (SmoothJoin(prev) && (head > 0 || closed))
                    before = edges[prev].TangentAt(1);
                if (SmoothJoin(tail))
                    after = edges[Next(tail)].TangentAt(0);
            }
            var own = run.Select(i => points[i]!.Value).ToList();
            if (run.Count == 1 && !whole && before is null && after is null)
                return;
            // Each spline's points, with the run's joins' directions as conditions
            var joinDirections = new Vector3D[run.Count];
            if (run.Count > 1 || whole)
            {
                var combined = new List<SplinePoint>();
                var joinIndex = new int[run.Count];
                for (int r = 0; r < run.Count; r++)
                {
                    var pts = own[r];
                    if (r == 0)
                        combined.AddRange(pts);
                    else
                    {
                        // The join's point is the last one's end and this one's start: both points' conditions, once
                        var last = combined[^1];
                        combined[^1] = last with { Tangents = [.. Conditions(last), .. Conditions(pts[0])] };
                        combined.AddRange(pts.Skip(1));
                    }
                    joinIndex[r] = combined.Count - 1;
                }
                if (whole)
                {
                    // Closed round: the last point is the first; it goes, its conditions joining the first's
                    var last = combined[^1];
                    combined.RemoveAt(combined.Count - 1);
                    combined[0] = combined[0] with { Tangents = [.. Conditions(combined[0]), .. Conditions(last)] };
                    joinIndex[^1] = 0;
                }
                if (before is { } b)
                    combined[0] = combined[0].With(new SplineTangent.Along(b));
                if (after is { } a)
                    combined[^1] = combined[^1].With(new SplineTangent.Along(a));
                var (edge, parameters) = SplineBuilder.BuildWithParameters([.. combined], whole);
                var curve = edge.AsCurve();
                for (int r = 0; r < run.Count; r++)
                {
                    if (r == run.Count - 1 && !whole)
                        continue;   // the run's far end, no join of it
                    var direction = curve.Derivative(parameters[joinIndex[r]], 1);
                    // Splines out and back over one line stop where they turn: what is left of the derivative is rounding
                    if (!(direction.Magnitude > SplineBuilder.Stopped))
                        throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.JoinNotSmooth, string.Create(CultureInfo.InvariantCulture,
                                $"Join {run[r]} can't be made smooth: one spline through all the points stops there and turns straight back, so it has no direction for the splines to share. Give one of them a tangent there (SplineTangent.Along)."))
                            .WithValue("join", run[r]).WithValue("angle", Math.PI)]);
                    joinDirections[r] = direction.Normalized();
                }
            }
            for (int r = 0; r < run.Count; r++)
            {
                var pts = own[r].ToBuilder();
                bool joinsBefore = r > 0 || whole;
                bool joinsAfter = r < run.Count - 1 || whole;
                if (joinsBefore)
                    pts[0] = pts[0].With(new SplineTangent.Along(joinDirections[(r - 1 + run.Count) % run.Count]));
                else if (r == 0 && before is { } b)
                    pts[0] = pts[0].With(new SplineTangent.Along(b));
                if (joinsAfter)
                    pts[^1] = pts[^1].With(new SplineTangent.Along(joinDirections[r]));
                else if (r == run.Count - 1 && after is { } a)
                    pts[^1] = pts[^1].With(new SplineTangent.Along(a));
                rebuilt[run[r]] = pts.ToImmutable();
            }
        }

        for (int i = 0; i < n; i++)
            if (rebuilt[i] is { } pts)
                edges[i] = SplineBuilder.Build(pts, ((Spline)elements[i]).IsPeriodic);

        var wire = Wire.FromEdges(edges);
        if (!wire.TryGetValue(out var joined))
            throw Failures.Expected(ModelingDiagnostics.PathNotJoined,
                "The elements meet within their ends' tolerances, but the kernel couldn't join them into one wire.",
                wire.Diagnostics, shapes: [.. edges.Select(e => (Shape)e)]);

        // Each join asked smooth is, measured
        var joins = JoinsOf(joined, closed, [.. TopoUtil.Entities(joined, ShapeKind.Edge).Select(e => e.As<Edge>())]);
        foreach (var join in joins)
            if (SmoothJoin(join.Index) && !join.Smooth)
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.JoinNotSmooth, string.Create(CultureInfo.InvariantCulture,
                        $"Join {join.Index} was made smooth but turns {join.Angle.Degrees:G6}° as built."))
                    .WithValue("join", join.Index).WithValue("angle", join.Angle.Radians)]);
        return joined;
    }

    private static ImmutableArray<SplineTangent> Conditions(SplinePoint point) => point.Tangents.IsDefault ? [] : point.Tangents;

    /// <summary>The joins of a curve that is one chain.</summary>
    internal static ImmutableArray<CurveJoin> JoinsOf(Curve curve)
    {
        var shape = curve.Shape;
        if (shape.TryAs(out Edge edge) && !shape.IsDefault)
            return JoinsOf(edge, edge.IsClosed);
        var all = curve.Edges();
        if (shape.TryAs(out Wire wire) && !shape.IsDefault)
            return JoinsOf(wire, wire.IsClosed, all);
        var wires = curve.Wires();
        if (wires.Count != 1)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PathNotJoined, string.Create(CultureInfo.InvariantCulture,
                $"The curve is {wires.Count} separate chains of edges, not one, so it has no one sequence of joins."))]);
        if (wires[0].Edges().Count != curve.Edges().Count)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PathNotJoined,
                "The curve's edges branch, so it has no one sequence of joins.")]);
        return JoinsOf(wires[0], wires[0].IsClosed, all);
    }

    private static ImmutableArray<CurveJoin> JoinsOf(Edge edge, bool closed) =>
        closed ? [Measure(0, edge, edge)] : [];

    // In the chain's order (the wire's edges as they connect), each join indexed by where the edge it ends is in the
    // curve's Edges(), which may list them in another order (a curve holding a wire made from edges in any order)
    private static ImmutableArray<CurveJoin> JoinsOf(Wire wire, bool closed, IReadOnlyList<Edge> all)
    {
        var edges = wire.Edges().ToList();
        int IndexOf(Edge e)
        {
            for (int k = 0; k < all.Count; k++)
                if (all[k].IsSame(e))
                    return k;
            throw new InvalidOperationException("A wire's edge isn't among its curve's edges.");
        }
        var joins = ImmutableArray.CreateBuilder<CurveJoin>();
        for (int i = 0; i + 1 < edges.Count; i++)
            joins.Add(Measure(IndexOf(edges[i]), edges[i], edges[i + 1]));
        if (closed)
            joins.Add(Measure(IndexOf(edges[^1]), edges[^1], edges[0]));
        return joins.ToImmutable();
    }

    private static CurveJoin Measure(int index, Edge ending, Edge starting)
    {
        double angle = SplineBuilder.AngleBetween(ending.TangentAt(1), starting.TangentAt(0));
        return new CurveJoin(index, starting.StartPoint(), Angle.FromRadians(angle), angle <= Constants.AngularTolerance.Radians);
    }

    private static ModelingException NotJoined(int join, double distance, string message, double? tolerance = null)
    {
        var error = Diagnostic.Error(ModelingDiagnostics.PathNotJoined, message).WithValue("join", join).WithValue("distance", distance);
        return Failures.Failed([tolerance is { } t ? error.WithValue("tolerance", t) : error]);
    }
}
