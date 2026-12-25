// A referee for the record of what an operation made from what (kernel decisions 74001 to 74004): it works out from the
// geometry alone where each part of the input should be, never reading the record to do it, and says where the record
// disagrees. A part of the input is known by the surfaces that meet at it, each where the operation is known to move it.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>How an operation moves the faces it is given.</summary>
/// <param name="Offsets">How far each face's surface goes along its outward normal; 0 for one left where it is.</param>
/// <param name="Tilted">The plane a drafted face ends on, by its outward normal and a point; null for any other.</param>
/// <param name="Rounded">Whether the parts between moved faces are rounded: a corner's image is then only somewhere no
/// further out than its faces, not where they meet.</param>
/// <param name="Keeps">Whether the parts are kept where they were too, beside their moved images (a shell's walls).</param>
/// <param name="Tight">Whether a curved face's surface is judged past its own edges as closely as within them.</param>
internal sealed record FaceMoves(Func<Face, double> Offsets, Func<Face, (Vector3D Normal, Point3D At)?>? Tilted = null, bool Rounded = false, bool Keeps = false, bool Tight = false)
{
    /// <summary>An operation that leaves what it doesn't cut away where it was.</summary>
    public static FaceMoves None { get; } = new(_ => 0);
}

internal static class HistoryReferee
{
    private const double Near = 1e-5;

    /// <summary>
    /// Every disagreement between <paramref name="record"/> and the geometry, one line each. An edge or corner of a rounded offset
    /// that the record says is unknown goes to <paramref name="unknown"/> instead, where that is given.
    /// </summary>
    public static List<string> Faults(ModelHistory record, Shape input, Shape result, FaceMoves moves, List<string>? unknown = null)
    {
        var faults = new List<string>();
        var still = ReferenceEquals(moves, FaceMoves.None);
        var facesRound = Round(input);
        var resultRound = still ? [] : Round(result);
        var faceSamples = new Dictionary<Shape, List<Point3D>>(ShapeComparer.Same);
        // Whether the faces round a part of the result include one on each of the surfaces: where a rounding runs out along a
        // moved face, or a face ends short, a part can lie on the surfaces by chance
        bool Meets(Shape part, List<Func<Point3D, double>> surfaces) => surfaces.All(s => resultRound[part].Any(f =>
            (faceSamples.TryGetValue(f, out var at) ? at : faceSamples[f] = Samples(f)) is { Count: > 0 } points && points.All(p => Math.Abs(s(p)) <= Near)));
        var surfaces = TopoUtil.Unique(input, ShapeKind.Face).ToDictionary(f => f, f => Off((Face)f, moves), ShapeComparer.Same);
        var present = new HashSet<Shape>(ModelHistory.TrackedSubshapes([result]), ShapeComparer.Same);
        bool inwards = surfaces.Keys.Any(f => moves.Offsets((Face)f) < 0);
        double most = surfaces.Keys.Max(f => Math.Abs(moves.Offsets((Face)f)));
        foreach (var kind in (ShapeKind[])[ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex])
        {
            var points = TopoUtil.Unique(result, kind).Select(r => (Shape: r, At: Samples(r))).Where(r => r.At.Count > 0).ToList();
            var sampled = points.ToDictionary(r => r.Shape, r => r.At, ShapeComparer.Same);
            var namedBy = new HashSet<Shape>(ShapeComparer.Same);
            var due = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
            var unsaid = new List<Shape>();
            var fitting = new Dictionary<Shape, int>(ShapeComparer.Same);
            foreach (var source in TopoUtil.Unique(input, kind))
            {
                if (kind == ShapeKind.Edge && ((Edge)source).IsDegenerate)
                    continue;
                var generated = record.Generated(source);
                var modified = record.Modified(source);
                bool removed = record.IsRemoved(source), kept = present.Contains(source);
                if (removed && kept)
                    faults.Add($"{Name(source)} is called removed and is in the result");
                if (modified.FirstOrDefault(m => !present.Contains(m)) is { IsDefault: false } absent)
                    faults.Add($"{Name(source)} is said to be {Name(absent)}, which isn't in the result");
                if (!removed && !kept && !modified.Concat(generated).Any(present.Contains))
                    unsaid.Add(source);
                var images = modified.Concat(generated.Where(g => g.Type == kind)).Where(present.Contains).ToList();
                if (kept)
                    images.Add(source);
                var round = facesRound[source].Select(f => surfaces[f]).ToList();
                foreach (var image in images)
                {
                    namedBy.Add(image);
                    if (sampled.TryGetValue(image, out var at) && !(moves.Keeps && at.All(p => source.DistanceTo(p) <= Near)) && !(still ? Touches(at, source) || Touches(Samples(source), image) : Went(kind, source, at, round, moves.Rounded, most, inwards ? -1 : 1) || Covers(image, at, round)))
                        faults.Add($"{Name(source)} is said to be {Name(image)}, which isn't where it went ({Off(facesRound[source], surfaces, at)})");
                }
                // A face made of an edge, or of a vertex, by rounding is that far from it
                if (moves.Rounded && kind != ShapeKind.Face)
                    foreach (var made in generated.Where(g => g.Type == ShapeKind.Face && present.Contains(g)))
                        if (Samples(made).Any(p => Math.Abs(source.DistanceTo(p) - most) > Near && !(moves.Keeps && source.DistanceTo(p) <= Near)))
                            faults.Add($"{Name(source)} is said to have made {Name(made)}, which isn't {most} from it");
                // What of the result must be this: what lies on it, or lies where all the surfaces that meet at it went
                if (!still && !Pinned(kind, facesRound[source]))
                    continue;
                double reach = still ? Near : 4 * most + Near;
                foreach (var (shape, at) in points)
                    if (still ? at.All(p => source.DistanceTo(p) <= Near) : Fits(at, round, false) && (kind == ShapeKind.Face || Meets(shape, round)))
                    {
                        fitting[source] = fitting.GetValueOrDefault(source) + 1;
                        if (!still && most > 0 && !at.All(p => source.DistanceTo(p) <= reach))
                            continue;
                        if (!due.TryGetValue(shape, out var sources))
                            due[shape] = sources = [];
                        sources.Add(source);
                    }
            }
            // Two edges or corners of the same faces, before or after, can't be told apart by them: unknown is right
            bool Twins(Shape source) => !still && kind != ShapeKind.Face
                && (TopoUtil.Unique(input, kind).Count(s => facesRound[s].SetEquals(facesRound[source])) > 1 || fitting.GetValueOrDefault(source) > 1);
            bool mayBeUnknown = unknown is not null && moves.Rounded && kind != ShapeKind.Face;
            (mayBeUnknown ? unknown! : faults).AddRange(unsaid.Where(s => !Twins(s)).Select(s => $"{Name(s)} is not accounted for"));
            foreach (var (shape, sources) in due)
                if (!namedBy.Contains(shape) && !sources.Any(s => unsaid.Contains(s, ShapeComparer.Same) && (mayBeUnknown || Twins(s))))
                    faults.Add($"{Name(shape)} is where {Name(sources[0])} went, and the record doesn't say so ({(record.IsRemoved(sources[0]) ? "removed" : "silent")})");
        }
        return faults;
    }

    /// <summary>
    /// Whether an edge or corner of the input could have gone to one of its own kind (the image, and points of it), by the surfaces
    /// of the faces that meet at it, each where the operation moves it. Bodies that only touch there each go their own way, so
    /// those of one body are enough. One image may stand for two parts whose gap closed, so only some of it need be near; the
    /// corner of a closed edge alone may be anywhere along it.
    /// </summary>
    internal static Func<Shape, Shape, List<Point3D>, bool> Went(Shape input, FaceMoves moves)
    {
        var solids = TopoUtil.Unique(input, ShapeKind.Solid).ToList();
        var bodies = (solids.Count > 0 ? solids : [input]).Select(Round).ToList();
        var faces = bodies.SelectMany(b => b.Keys).Where(s => s.Type == ShapeKind.Face).Distinct(ShapeComparer.Same).ToList();
        // A drafted face turns about a line, so its edges go no further than the angle's sine of the part's size
        double most = faces.Max(f => moves.Tilted?.Invoke((Face)f) is not null ? 0.2 : Math.Abs(moves.Offsets((Face)f)));
        int way = faces.Any(f => moves.Offsets((Face)f) < 0) ? -1 : 1;
        // Of each body its own: a face two share goes outwards from the one and from the other
        var surfaces = bodies.ToDictionary(b => b, b => b.Keys.Where(s => s.Type == ShapeKind.Face).ToDictionary(f => f, f =>
        {
            try
            {
                return Off((Face)f, moves);
            }
            catch (InvalidOperationException)
            {
                return (Func<Point3D, double>?)null;
            }
        }, ShapeComparer.Same));
        return (source, image, at) => bodies.Where(b => b.ContainsKey(source)).Any(b =>
        {
            var known = b[source].Select(f => surfaces[b][f]).OfType<Func<Point3D, double>>().ToList();
            bool all = known.Count == b[source].Count;
            // A corner where more than three faces meet, or two in one line, may come apart
            bool fits = Fits(at, known, moves.Rounded && source.Type == ShapeKind.Vertex, way) || Covers(image, at, known)
                || known.Count > 3 && known.Count(s => at.All(p => Math.Abs(s(p)) <= Near)) >= (source.Type == ShapeKind.Edge ? 2 : 3);
            return fits && (all && source.Type == ShapeKind.Vertex && known.Count < 3 && ClosedEdgeOf(input, source) is { } closed && at.Any(p => closed.DistanceTo(p) <= 8 * most) || at.Any(p => source.DistanceTo(p) <= 8 * most));
        });
    }

    /// <summary>The closed edge whose one corner a vertex is, which may be anywhere along it; null for any other.</summary>
    internal static Shape? ClosedEdgeOf(Shape input, Shape vertex) =>
        TopoUtil.Unique(input, ShapeKind.Edge).Where(e => TopoUtil.Unique(e, ShapeKind.Vertex).ToList() is [var only] && only.IsSame(vertex)).Select(e => (Shape?)e).FirstOrDefault();

    // Enough surfaces to know a shape by where they meet: two for an edge; three no two of which are tangent there for a vertex
    private static bool Pinned(ShapeKind kind, IReadOnlyCollection<Shape> faces) => faces.Count >= (kind == ShapeKind.Face ? 1 : kind == ShapeKind.Edge ? 2 : 3);

    // On every surface or, where corners are rounded, on at least one and no further out than any (further in, for an offset inwards)
    private static bool Fits(List<Point3D> points, List<Func<Point3D, double>> surfaces, bool rounded, int way = 1) =>
        points.All(p => rounded ? surfaces.All(s => way * s(p) <= Near) && surfaces.Any(s => Math.Abs(s(p)) <= Near) : surfaces.All(s => Math.Abs(s(p)) <= Near));

    // Whether points are where a source went. A corner of more than three faces can come apart into several, each where three of
    // them meet, so near it
    private static bool Went(ShapeKind kind, Shape source, List<Point3D> points, List<Func<Point3D, double>> surfaces, bool rounded, double most, int way) =>
        kind == ShapeKind.Vertex && !rounded && surfaces.Count > 3 && most > 0
            ? source.DistanceTo(points[0]) <= 4 * most && surfaces.Count(s => Math.Abs(s(points[0])) <= Near) >= 3
            : Fits(points, surfaces, rounded && kind != ShapeKind.Face, way);

    // Whether a vertex stands for a corner that came apart: the kernel covers it with one vertex of a wide tolerance, seeds 1000
    // and 1280, which is a fault of the shape (its tolerance says how far off it is) and not of the record
    private static bool Covers(Shape image, List<Point3D> at, List<Func<Point3D, double>> surfaces) =>
        image.Type == ShapeKind.Vertex && ((Vertex)image).Tolerance is > Near and var wide && surfaces.All(s => Math.Abs(s(at[0])) <= wide);

    private static bool Touches(List<Point3D> points, Shape on) => points.Any(p => on.DistanceTo(p) <= Near);

    // How far a point is outside the surface a face lies on, once that is moved: worked out here for the four kinds the parts have
    internal static Func<Point3D, double> Off(Face face, FaceMoves moves)
    {
        if (moves.Tilted?.Invoke(face) is var (normal, through))
            return p => (p - through).Dot(normal) - moves.Offsets(face);
        double by = moves.Offsets(face);
        if (!face.TryGetSurface(out var surface))
            throw new InvalidOperationException("A face of the input has no surface");
        while (surface is TrimmedSurface trimmed)
            surface = trimmed.BasisSurface;
        var on = Samples(face)[0];
        Func<Point3D, double> away, bend = _ => 1;
        switch (surface)
        {
            case PlaneSurface plane:
                away = p => (p - plane.Plane.Origin).Dot(plane.Plane.Axis.Direction);
                break;
            case SphericalSurface sphere:
                away = p => p.DistanceTo(sphere.Sphere.Origin) - sphere.Radius;
                bend = _ => 2 * sphere.Radius;
                break;
            case CylindricalSurface cylinder:
                var (centre, axis) = (cylinder.Cylinder.Origin, cylinder.Cylinder.Axis.Direction);
                away = p => Radial(p, centre, axis, out _) - cylinder.Radius;
                bend = _ => 2 * cylinder.Radius;
                break;
            case ConicalSurface cone:
                var (at, along) = (cone.Cone.Origin, cone.Cone.Axis.Direction);
                away = p => (Radial(p, at, along, out var height) - cone.ReferenceRadius) * Math.Cos(cone.SemiAngle.Radians) - height * Math.Sin(cone.SemiAngle.Radians);
                bend = p => 2 * Radial(p, at, along, out _);
                break;
            default:
                throw new InvalidOperationException($"The referee knows no {surface.GetType().Name}");
        }
        // Outwards, as the face's normal goes
        double side = away(on + face.NormalAt(on) * 1e-3) > away(on) ? 1 : -1;
        if (surface is PlaneSurface)
            return p => side * away(p) - by;
        // Past its own edges a mitred join carries a curved face on straight (decision 2898), so off the surface by about the
        // square of how far, over its diameter
        return p =>
        {
            double off = side * away(p) - by, beyond = face.DistanceTo(p);
            double slack = moves.Tight || beyond <= Math.Abs(by) + Near ? 0 : beyond * beyond / Math.Max(1, bend(p));
            return Math.Sign(off) * Math.Max(0, Math.Abs(off) - slack);
        };
    }

    private static double Radial(Point3D p, Point3D origin, Direction3D axis, out double height)
    {
        var v = p - origin;
        height = v.Dot(axis);
        return Math.Sqrt(Math.Max(0, v.Dot(v) - height * height));
    }

    // Each vertex, edge and face of a shape with the faces that meet there
    private static Dictionary<Shape, HashSet<Shape>> Round(Shape shape)
    {
        var round = new Dictionary<Shape, HashSet<Shape>>(ShapeComparer.Same);
        foreach (var face in TopoUtil.Unique(shape, ShapeKind.Face))
            foreach (var sub in TopoUtil.Unique(face, ShapeKind.Edge).Concat(TopoUtil.Unique(face, ShapeKind.Vertex)).Append(face))
            {
                if (!round.TryGetValue(sub, out var faces))
                    round[sub] = faces = new HashSet<Shape>(ShapeComparer.Same);
                faces.Add(face);
            }
        return round;
    }

    /// <summary>Points of a shape: five along an edge, and up to eight inside a face, spread over it.</summary>
    private static List<Point3D> Samples(Shape shape)
    {
        if (shape.Type == ShapeKind.Vertex)
            return [((Vertex)shape).Point];
        if (shape.Type == ShapeKind.Edge)
            return ((Edge)shape).IsDegenerate ? [] : [.. ((double[])[0.13, 0.31, 0.5, 0.71, 0.89]).Select(t => ((Edge)shape).PositionAt(t))];
        var points = new List<Point3D>();
        foreach (int n in (int[])[7, 23])
            for (int q = 0; q < n * n && points.Count < 8; q++)
            {
                int w = q * 19 % (n * n);
                var p = TopoUtil.FacePosition((Face)shape, (w / n + 0.47) / n, (w % n + 0.53) / n);
                if (On((Face)shape, p))
                    points.Add(p);
            }
        return points;

        // A point the kernel can't place (it says so, by a failure) is no sample
        static bool On(Face face, Point3D p)
        {
            try
            {
                return TopoUtil.PointOnFace(face, p);
            }
            catch (ModelingException)
            {
                return false;
            }
        }
    }

    // How far off each of the faces' surfaces the points are, for a fault's message
    private static string Off(IEnumerable<Shape> faces, Dictionary<Shape, Func<Point3D, double>> surfaces, List<Point3D> at) =>
        string.Join(", ", faces.Select(f => FormattableString.Invariant($"{((Face)f).GeometryKind} {at.Max(p => Math.Abs(surfaces[f](p))):G3}")));

    private static string Name(Shape s)
    {
        if (s.BoxWithWarnings().IsEmpty)
            return $"an empty {s.Type}";
        var c = s.Type == ShapeKind.Vertex ? ((Vertex)s).Point : s.BoxWithWarnings().Center;
        return FormattableString.Invariant($"the {s.Type} about ({c.X:0.###}, {c.Y:0.###}, {c.Z:0.###})");
    }
}
