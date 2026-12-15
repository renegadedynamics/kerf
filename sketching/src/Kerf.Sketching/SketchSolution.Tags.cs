using System.Collections.Concurrent;
using System.Collections.Immutable;
using System.Globalization;
using Kerf.Modeling;
using Kerf.Topology;

namespace Kerf.Sketching;

public sealed partial class SketchSolution
{
    // Each Curve asked for, made once (by what was asked), so the same call gives the very same sub-shapes
    private readonly ConcurrentDictionary<string, Lazy<Result<Curve>>> _curves = new(StringComparer.Ordinal);

    /// <summary>
    /// The solved curves, as <see cref="Edges()"/> makes them (reference geometry too, if <paramref name="includeReferences"/>),
    /// as one <see cref="Curve"/> carrying the sketch's tags (<see cref="ConstrainedSketch.Tags"/>; decision 83006): each
    /// edge its curve's tags, and each end of an edge the tags of its point and of every point <c>Coincident</c> constraints
    /// join to it. Give it to <c>Operations.FindRegions</c>, and the faces carry the tags on (<see cref="ModelShape.Tagged(string)"/>).
    /// Made once for each of the two: asked again, it is the same object.
    /// </summary>
    /// <returns>
    /// The curve, with the warning <see cref="SketchingDiagnostics.TagNotOnCurve"/> for each tag on a point that is no edge's
    /// end (a center, a spline's inner control point, a point on its own) or on a curve left out.
    /// </returns>
    public Result<Curve> ToCurve(bool includeReferences = false) =>
        _curves.GetOrAdd(includeReferences ? "\u0001all" : "\u0001profile",
                         _ => new(() => CurveOf(Entities.Where(e => e is not SketchPoint && (includeReferences || !e.IsReference))))).Value;

    /// <summary>
    /// The solved curves with the ids given (reference geometry among them, if named), as one <see cref="Curve"/> carrying
    /// the sketch's tags, as <see cref="ToCurve(bool)"/> makes it; the same ids, in any order, give the same object.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="curves"/> is null.</exception>
    /// <exception cref="ArgumentException">An id names no entity, or a point.</exception>
    public Result<Curve> ToCurve(IEnumerable<string> curves)
    {
        LayerArgumentNullException.ThrowIfNull(curves);
        var ids = new SortedSet<string>(StringComparer.Ordinal);
        foreach (var id in curves)
        {
            var entity = Sketch.Entity(id ?? throw new LayerArgumentNullException(nameof(curves), "An id is null."));
            if (entity is SketchPoint)
                throw new LayerArgumentException($"'{id}' is a point; a curve is asked for.", nameof(curves));
            ids.Add(id);
        }
        return _curves.GetOrAdd("\u0002" + string.Join('\u0002', ids), _ => new(() => CurveOf(Entities.Where(e => ids.Contains(e.Id))))).Value;
    }

    // The curve of these entities, tagged
    private Result<Curve> CurveOf(IEnumerable<SketchEntity> chosen)
    {
        var edges = new List<(SketchEntity Entity, Edge Edge)>();
        var included = new HashSet<string>(StringComparer.Ordinal);
        foreach (var entity in chosen)
        {
            if (Solving.SketchSolver.IsDegenerate(entity, out _))
                continue;
            edges.Add((entity, MakeEdge(entity)));
            included.Add(entity.Id);
        }
        var curve = new Curve(edges.Select(e => e.Edge));
        var tags = Sketch.Tags;
        if (tags.Count == 0)
            return Result<Curve>.Success(curve);

        var placed = new List<(string Tag, IShape SubShape)>();
        var marks = new List<(string Tag, Edge Edge, double Fraction)>();
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        var groups = Sketch.CoincidentGroups();
        var byId = edges.ToDictionary(e => e.Entity.Id, e => e.Edge, StringComparer.Ordinal);
        foreach (var (path, on) in tags)
        {
            if (Sketch.IsDerived(path))
            {
                // A derived point: a point along its curve's edge, which it doesn't split (decision 84007)
                var derived = Sketch.DerivedPoints.First(d => d.Id == path);
                Derived.TryGetValue(path, out var value);
                if (value is not { Global: not null })
                    foreach (var t in on)
                        warnings.Add(NotOnCurve(t, path, $"the derived point '{path}' wasn't found ({value?.Failure?.Message ?? "no solution value"})"));
                else if (byId.TryGetValue(derived.Curve, out var along))
                    marks.AddRange(on.Select(t => (t, along, value.Fraction)));
                else
                    foreach (var t in on)
                        warnings.Add(NotOnCurve(t, path, $"its curve '{derived.Curve}' isn't in it ({WhyLeftOut(Sketch.Entity(derived.Curve))})"));
                continue;
            }
            if (Sketch.TryGetEntity(path, out var tagged) && tagged is not SketchPoint)
            {
                // A curve: its edge, if it is in the curve
                if (byId.TryGetValue(path, out var edge))
                    placed.AddRange(on.Select(t => (t, (IShape)edge)));
                else
                    foreach (var t in on)
                        warnings.Add(NotOnCurve(t, path, $"the curve '{path}' isn't in it ({WhyLeftOut(tagged)})"));
                continue;
            }
            // A point: the edge ends at it and at the points joined to it
            var vertices = new List<Vertex>();
            foreach (var point in groups.TryGetValue(path, out var group) ? group : [path])
                if (EndVertex(point, byId) is { } vertex && !vertices.Any(v => v.IsSame(vertex)))
                    vertices.Add(vertex);
            if (vertices.Count > 0)
                foreach (var t in on)
                    placed.AddRange(vertices.Select(v => (t, (IShape)v)));
            else
                foreach (var t in on)
                    warnings.Add(NotOnCurve(t, path, $"the point '{path}' is no end of a curve in it, nor coincident with one"));
        }
        if (placed.Count > 0)
            curve = curve.WithTags(placed);
        foreach (var (tag, edge, fraction) in marks)
            curve = curve.WithTag(tag, edge, fraction);
        return Result<Curve>.Success(curve, warnings.ToImmutable());
    }

    // Why a curve isn't in the Curve asked for
    private string WhyLeftOut(SketchEntity entity) =>
        Solving.SketchSolver.IsDegenerate(entity, out string why) ? $"it has collapsed: {why}"
        : entity.IsReference ? "it is reference geometry, left out unless asked for"
        : "it wasn't asked for";

    // The vertex at an entity's start or end, where the entity's edge is in the curve and its vertex is the point solved
    private Vertex? EndVertex(string point, Dictionary<string, Edge> byId)
    {
        int dot = point.IndexOf('.');
        if (dot < 0)
            return null;   // a point entity is no curve's end
        string id = point[..dot], name = point[(dot + 1)..];
        if (name is not ("start" or "end") || !byId.TryGetValue(id, out var edge))
            return null;
        var at = GlobalPoint(point);
        // Its own edge's vertex there: an arc's or line's end is its solved point; an elliptical arc's, within the solve's
        // residual; a spline's end control point is on it only where it is clamped
        Vertex? found = null;
        foreach (var vertex in edge.Vertices())
            if (vertex.Point.DistanceTo(at) <= Math.Max(vertex.Tolerance, 10 * ConstrainedSketch.Tolerance)
                && (found is not { } had || vertex.Point.DistanceTo(at) < had.Point.DistanceTo(at)))
                found = vertex;
        return found;
    }

    private static Diagnostic NotOnCurve(string tag, string path, string why) =>
        Diagnostic.Warning(SketchingDiagnostics.TagNotOnCurve,
                string.Create(CultureInfo.InvariantCulture, $"The tag \"{tag}\" is on nothing of the curve made: {why}."))
            .WithIds(tag, path);
}
