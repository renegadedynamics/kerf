// A referee for the tags an operation's result carries (decisions 77001 to 77004): it asks where things lie, never what the
// operation recorded, and says where the tags disagree. It judges one step at a time: after several, another body's face may
// lie where a tagged one was cut away, which is no fault.
using Kerf.Geometry;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>Where an operation puts what it was given.</summary>
/// <param name="Map">The transformation of a copy (a mirror, a scale); null where nothing is moved.</param>
/// <param name="Offsets">How far each face goes along its outward normal, where the operation moves faces; null where none.</param>
/// <param name="Keeps">Whether faces moved also stay where they were (a shell's walls), the moved ones being new and untagged.</param>
/// <param name="Reach">How far from an edge or vertex what is made from it may be (a fillet's round, an extrusion's side).</param>
/// <param name="Judged">The kinds judged; a kind the operation moves by no known rule isn't.</param>
internal sealed record TagMoves(Transform3D? Map = null, Func<Face, double>? Offsets = null, bool Keeps = false, double Reach = 0, params ShapeKind[] Judged)
{
    public static TagMoves None { get; } = new();

    /// <summary>A cut's tools give a tag to nothing the part already had (decision 77007).</summary>
    public static TagMoves Cut { get; } = new() { ToolsMake = true };

    public bool ToolsMake { get; init; }

    /// <summary>Whether what is made of a sub-shape's own kind, where it is gone, is it in a new place (decision 77008): an
    /// extrusion both ways, an offset, a draft. A loft's side edge isn't the edge of a section it crosses.</summary>
    public bool Replaces { get; init; }

    /// <summary>Whether each edge of the profile makes a face, which must have its tag, or the tag be unknown.</summary>
    public bool Sides { get; init; }

    /// <summary>Whether all it is given are worked on alike, none a tool: a loft's sections. The losses of each are warned of.</summary>
    public bool Alike { get; init; }

    /// <summary>The edges the operation was asked to round; null where the test doesn't say. Another may be swallowed whole by the
    /// round of one of these, and lie nearer to it.</summary>
    public IReadOnlyList<Edge>? Picked { get; init; }

    /// <summary>Whether a sub-shape could have gone to the points given of its own kind, by the surfaces that meet there and not
    /// by distance; null where that isn't known.</summary>
    public Func<Shape, Shape, List<Point3D>, bool>? Went { get; init; }

    /// <summary>Whether a face made from an edge or a vertex is nearer to it than to any other: a fillet's, a chamfer's.</summary>
    public bool Rounds { get; init; }

    public static TagMoves Within(double reach) => new(Reach: reach);

    public IEnumerable<ShapeKind> Kinds => Judged is { Length: > 0 } kinds ? kinds : [ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face];
}

/// <summary>What the referee looked at, for the figures of a run.</summary>
internal sealed class TagTally
{
    /// <summary>Pieces of the result lying on something tagged, for each kind; how many have the tag; how many are said to be unknown.</summary>
    public Dictionary<ShapeKind, (int Due, int Has, int Unknown)> Pieces { get; } = [];

    public int Lost { get; set; }

    public int Unknown { get; set; }

    public int Asked { get; set; }

    public void Add(ShapeKind kind, bool has, bool unknown)
    {
        var (due, had, said) = Pieces.GetValueOrDefault(kind);
        Pieces[kind] = (due + 1, had + (has ? 1 : 0), said + (!has && unknown ? 1 : 0));
    }

    public override string ToString() =>
        string.Join("; ", Pieces.OrderBy(p => p.Key.ToString()).Select(p => $"{p.Key} {p.Value.Has}/{p.Value.Due} ({p.Value.Unknown} unknown)")) + $"; {Asked} tags given, {Lost} lost, {Unknown} unknown";
}

internal static class TagReferee
{
    private const double Near = 1e-5;

    /// <summary>
    /// Every disagreement between the tags of <paramref name="made"/> and the geometry, one line each. The first of
    /// <paramref name="given"/> is the one the operation works on, whose losses it must warn of.
    /// </summary>
    public static List<string> Faults(IReadOnlyList<ModelShape> given, ModelShape made, TagMoves moves, TagTally? tally = null)
    {
        var faults = new List<string>();
        var warned = made.WarningHistory.Own;
        bool Said(DiagnosticCode code, string tag) => warned.Any(w => w.Code == code && w.Ids.Contains(tag));
        // What each tag is on in the result, and how asking for it answers
        var codes = new Dictionary<string, DiagnosticCode?>();
        DiagnosticCode? CodeOf(string tag) => codes.TryGetValue(tag, out var c) ? c : codes[tag] = made.Tagged(tag).Error?.Code;
        var back = moves.Map?.Inverted();
        var pieces = moves.Kinds.SelectMany(k => Of(made, k)).Select(p => (Piece: p, Tags: made.TagsOf(p).ToHashSet(), At: Samples(p) is var s && back is { } t ? [.. s.Select(q => q.Transformed(t))] : s))
            .Where(p => p.At.Count > 0).ToList();
        var boxes = pieces.Select(p => back is null ? Bounds(p.Piece) : Round(p.At)).ToList();
        var due = new HashSet<(int Piece, string Tag)>();
        // What a cut's part had already, and the tools' tags that may not be on it
        var barred = new HashSet<(int Piece, string Tag)>();
        var had = moves.ToolsMake ? moves.Kinds.SelectMany(k => Of(given[0], k)).Select(s => (Shape: s, Box: Bounds(s).Enlarged(1e-3))).ToList() : [];
        // The edges rounded away: a round is of one of these, and an edge still there made none
        var rims = moves.Rounds ? Of(given[0], ShapeKind.Edge).Where(e => !Of(made, ShapeKind.Edge).Any(left => Samples(e).Count(p => Away(left, p) <= Near) > 1)).ToList() : [];
        if (moves.Picked is { } picked)
            rims = RunOn(rims, picked);
        // The new faces: those that lie on none given
        var rounds = moves.Rounds ? pieces.Where(p => p.Piece.Type == ShapeKind.Face && !Of(given[0], ShapeKind.Face).Any(f => !Bounds(f).Enlarged(1e-3).Disjoint(Bounds(p.Piece)) && Lies(p.At, f)))
            .Select(p => p.Piece).ToList() : [];
        foreach (var (input, main) in given.Select((g, i) => (g, moves.Alike || i == 0)))
        {
            var sources = moves.Kinds.Concat([ShapeKind.Edge, ShapeKind.Vertex]).Distinct().SelectMany(k => Of(input, k))
                .Select(s => (Source: s, Tags: input.TagsOf(s))).Where(s => s.Tags.Length > 0).ToList();
            foreach (var (source, tags) in sources)
            {
                var near = new List<int>();
                bool there = false;
                double by = source.Type == ShapeKind.Face ? moves.Offsets?.Invoke((Face)source) ?? 0 : 0;
                bool moved = by != 0;
                var box = Round(Samples(source)) is { } round ? Bounds(source).Enlarged(Math.Abs(by) + (moves.Went is null ? moves.Reach : 4) + 1e-3) : default;
                for (int i = 0; i < pieces.Count; i++)
                {
                    if (box.Disjoint(boxes[i]))
                        continue;
                    var (piece, has, at) = pieces[i];
                    if (piece.Type != source.Type)
                    {
                        // Made from it: a face from an edge or vertex, an edge from a vertex
                        bool rounding = moves.Rounds && piece.Type == ShapeKind.Face && source.Type == ShapeKind.Edge;
                        if (Rank(piece) > Rank(source) && has.Overlaps(tags)
                            && (rounding && Beside(source, piece) || at.All(p => Away(source, p) <= moves.Reach + Near) || moves.Sides && Samples(source).All(p => Away(piece, p) <= Near))
                            && (!rounding || rims.Any(e => e.IsSame(source)) && (Beside(source, piece) || !rims.Any(e => !e.IsSame(source) && Mean(e, at) < Mean(source, at) - Near))))
                            due.UnionWith(tags.Where(has.Contains).Select(t => (i, t)));
                        continue;
                    }
                    bool lies = moved && !moves.Keeps ? Faces(at, (Face)source, by) : Lies(at, source);
                    if (lies && !main && had.Any(h => h.Shape.Type == piece.Type && !h.Box.Disjoint(boxes[i]) && Lies(at, h.Shape)))
                    {
                        barred.UnionWith(tags.Select(t => (i, t)));
                        there = true;
                        continue;
                    }
                    there |= lies;
                    if (!lies && (moves.Went is { } went && source.Type != ShapeKind.Face ? went(source, piece, at)
                                  : at.All(p => Away(source, p) <= moves.Reach + Near) || moves.Replaces && Samples(source).All(p => Away(piece, p) <= moves.Reach + Near)))
                        near.Add(i);
                    // A tag may be on something that shares less than is due: a corner of a merged face
                    if (lies || moved && !moves.Keeps && moves.Went is not null && Nearest((Face)source, at) || !moved && Touches(source, piece, at, back is null))
                        due.UnionWith(tags.Select(t => (i, t)));
                    if (!lies || !moves.Kinds.Contains(source.Type))
                        continue;
                    foreach (var tag in tags)
                    {
                        bool unknown = CodeOf(tag) == ModelingDiagnostics.TagUnknown;
                        tally?.Add(source.Type, has.Contains(tag), unknown);
                        if (!has.Contains(tag) && !unknown)
                            faults.Add($"{Name(piece)} lies on {Name(source)}, tagged {tag}, and hasn't the tag ({made.Tagged(tag).Error?.Message ?? "found elsewhere"})");
                    }
                }
                // One of its own kind made from it may have its tag only where it is gone itself, it is said that not all is
                // known, or it is a corner of four faces or more that came apart
                if (moves.Replaces || source.Type == ShapeKind.Face)
                    foreach (int i in near)
                        due.UnionWith(tags.Where(t => !there || moves.Went is not null && (CodeOf(t) == ModelingDiagnostics.TagUnknown
                            || source.Type == ShapeKind.Vertex && Of(input, ShapeKind.Face).Count(f => TopoUtil.Unique(f, ShapeKind.Vertex).Any(v => v.IsSame(source))) > 3)).Select(t => (i, t)));
            }
            if (moves.Sides)
                foreach (var (source, tags) in sources.Where(s => s.Source.Type == ShapeKind.Edge))
                    foreach (var tag in tags.Where(t => CodeOf(t) is null && !made.Tagged(t).Value.Any(s => s.Type == ShapeKind.Face)))
                        faults.Add($"{Name(source)}, tagged {tag}, made a face that hasn't the tag");
            // Each tag given is on something, or its going is said
            foreach (var tag in input.Tags)
            {
                var code = CodeOf(tag);
                if (tally is not null)
                {
                    tally.Asked++;
                    tally.Lost += code == ModelingDiagnostics.TagNotFound ? 1 : 0;
                    tally.Unknown += code == ModelingDiagnostics.TagUnknown ? 1 : 0;
                }
                if (code is null || code == ModelingDiagnostics.TagUnknown && (!main || Said(ModelingDiagnostics.TagUnknown, tag) || input.Tagged(tag).IsFailure))
                    continue;
                if (code != ModelingDiagnostics.TagNotFound)
                    faults.Add($"{tag}: {code?.Value}, without a warning");
                else if (main && !Said(ModelingDiagnostics.TagLost, tag))
                    faults.Add($"{tag} went without a warning: {made.Tagged(tag).Error!.Message}");
                else if (!main && Said(ModelingDiagnostics.TagLost, tag) && !given[0].Tags.Contains(tag))
                    faults.Add($"{tag} was a tool's, and its loss is warned of");
            }
        }
        for (int i = 0; i < pieces.Count; i++)
            foreach (var tag in pieces[i].Tags)
                if (!due.Contains((i, tag)) && (barred.Contains((i, tag)) || !Overlaps(pieces[i].Piece, tag)))
                    faults.Add($"{Name(pieces[i].Piece)} has the tag {tag} and lies on nothing that had it");
        return faults;

        // Whether a face is the nearest of the new ones to its edge anywhere along it: a short edge's round may run on past it and
        // be nearer another on the whole
        bool Beside(Shape edge, Shape piece) => rounds.Count > 0 && Samples(edge).Any(p => rounds.Min(r => Away(r, p)) is var least && least < moves.Reach && Away(piece, p) <= least + Near);

        // Whether a piece lies wholly on the surface of a face moved out, further along it than the face went: of the faces whose
        // surfaces it lies on, this is the nearest
        bool Nearest(Face source, List<Point3D> at)
        {
            bool On(Shape f)
            {
                try
                {
                    var off = HistoryReferee.Off((Face)f, new(moves.Offsets!));
                    return at.All(p => Math.Abs(off(p)) <= Near);
                }
                catch (InvalidOperationException)
                {
                    return false;
                }
            }
            return On(source) && Mean(source, at) is var own && !Of(given[0], ShapeKind.Face).Any(f => !f.IsSame(source) && On(f) && Mean(f, at) < own - Near);
        }

        // Looked at closely before it is faulted: two faces may share less than the points spread over them find
        bool Overlaps(Shape piece, string tag) => piece.Type == ShapeKind.Face && back is null && moves.Offsets is null
            && given.SelectMany(g => Of(g, ShapeKind.Face).Where(f => g.TagsOf(f).Contains(tag))).Any(f => Spread((Face)piece, 60).Any(p => Away(f, p) <= Near));
    }

    private static IEnumerable<Point3D> Spread(Face face, int n) =>
        from i in Enumerable.Range(0, n) from j in Enumerable.Range(0, n)
        let p = TopoUtil.FacePosition(face, (i + 0.47) / n, (j + 0.53) / n) where Inside(face, p) select p;

    // One that can't be told from outside isn't used
    private static bool Inside(Face face, Point3D p) => face.IsOnFace(p, 1e-6).TryGetValue(out bool on) && on;

    // Asked of the kernel, so that a distance not proved the least is no warning; a fault of the measure is far from everything
    private static double Away(Shape shape, Point3D p) =>
        Kerf.Measurement.MeasureOperations.Distance(shape, Kerf.Construction.ShapeFactory.VertexAt(p)).TryGetValue(out var d) ? d.Value : double.PositiveInfinity;

    // The edges picked with those that run on smoothly from them, as a round does
    private static List<Shape> RunOn(List<Shape> gone, IReadOnlyList<Edge> picked)
    {
        var run = gone.Where(e => picked.Any(p => ((Shape)p).IsSame(e))).ToList();
        for (int i = 0; i < run.Count; i++)
            foreach (var next in gone.Where(e => !run.Any(r => r.IsSame(e))).ToList())
                if (Ends(run[i]).Any(a => Ends(next).Any(b => a.At.IsSame(b.At) && a.Way.Dot(b.Way) < -0.98)))
                    run.Add(next);
        return run;

        // Each end of an edge, and the way the edge leaves it
        static IEnumerable<(Shape At, Vector3D Way)> Ends(Shape edge) => TopoUtil.Unique(edge, ShapeKind.Vertex).Select(v =>
        {
            var at = ((Vertex)v).Point;
            var way = (((Edge)edge).PositionAt(0.02) is var a && ((Edge)edge).PositionAt(0.98) is var b && a.DistanceTo(at) < b.DistanceTo(at) ? a : b) - at;
            return (v, way / way.Magnitude);
        });
    }

    private static double Mean(Shape shape, List<Point3D> at) => at.Average(p => Away(shape, p));

    private static int Rank(Shape s) => s.Type switch { ShapeKind.Vertex => 0, ShapeKind.Edge => 1, _ => 2 };

    private static List<Shape> Of(ModelShape shape, ShapeKind kind) =>
        [.. TopoUtil.Unique(shape.Shape, kind).Where(s => kind != ShapeKind.Edge || !((Edge)s).IsDegenerate)];

    private static BoundingBox Bounds(Shape shape) => Kerf.Measurement.MeasureOperations.Bounds(shape, optimal: false).Value;

    private static BoundingBox Round(List<Point3D> at) => at.Count == 0 ? default
        : new(new(at.Min(p => p.X), at.Min(p => p.Y), at.Min(p => p.Z)), new(at.Max(p => p.X), at.Max(p => p.Y), at.Max(p => p.Z)));

    /// <summary>A vertex's point, five inside an edge, up to fourteen spread inside a face.</summary>
    internal static List<Point3D> Samples(Shape shape)
    {
        if (shape.Type == ShapeKind.Vertex)
            return [((Vertex)shape).Point];
        if (shape.Type == ShapeKind.Edge)
            return [.. Middles.Select(t => ((Edge)shape).PositionAt(t))];
        var points = new List<Point3D>();
        foreach (int n in (int[])[7, 23])
        {
            points.Clear();
            for (int q = 0; q < n * n && points.Count < 14; q++)
            {
                int cell = q * 19 % (n * n);
                var p = TopoUtil.FacePosition((Face)shape, (cell / n + 0.47) / n, (cell % n + 0.53) / n);
                if (Inside((Face)shape, p))
                    points.Add(p);
            }
            if (points.Count >= 4)
                break;
        }
        return points;
    }

    // Whether a piece lies on what was given: all of a vertex or edge; a fifth of a face's points, not all in a line
    private static bool Lies(List<Point3D> at, Shape source)
    {
        var hit = at.Where(p => Away(source, p) <= Near).ToList();
        if (source.Type != ShapeKind.Face)
            return hit.Count == at.Count;
        if (hit.Count < Math.Max(1, (at.Count + 4) / 5))
            return false;
        return hit.Count < 3 || !InLine(hit);
    }

    private static bool InLine(List<Point3D> points)
    {
        var a = points[0];
        var along = points.MaxBy(p => p.DistanceTo(a)) - a;
        return points.All(p => (p - a).Cross(along).Magnitude <= 1e-3 * along.Magnitude);
    }

    // Whether they share anything: points of the one on the other, either way. Not asked of a copy, which must be all there
    private static bool Touches(Shape source, Shape piece, List<Point3D> at, bool still) =>
        source.Type == ShapeKind.Edge ? Runs((Edge)piece, source) || still && Runs((Edge)source, piece)
        : at.Any(p => Away(source, p) <= Near) || still && Samples(source).Any(p => Away(piece, p) <= Near);

    // Whether an edge lies on another at any of its points and just beside it: one that only crosses doesn't
    private static bool Runs(Edge edge, Shape on) => Middles.Any(t => Away(on, edge.PositionAt(t)) <= Near && Away(on, edge.PositionAt(t + 0.004)) <= Near);

    private static readonly double[] Middles = [0.13, 0.31, 0.5, 0.71, 0.89];

    // Whether a piece is the source moved out by a distance: a fifth of its points are that far from inside the source, on its
    // outer side, not all in a line, as those of a face square to it are
    private static bool Faces(List<Point3D> at, Face source, double by)
    {
        var rim = (Shape)TopoUtil.MakeCompound(Of(source).ToList());
        var hit = at.Where(p => Math.Abs(Away(source, p) - Math.Abs(by)) <= Near && Away(rim, p) > Math.Abs(by) + 1e-5 && OnSide(source, p, by)).ToList();
        return hit.Count >= Math.Max(1, (at.Count + 4) / 5) && (hit.Count < 3 || !InLine(hit));
    }

    private static IEnumerable<Shape> Of(Face face) => TopoUtil.Unique(face, ShapeKind.Edge).Where(e => !((Edge)e).IsDegenerate);

    private static bool OnSide(Face source, Point3D p, double by)
    {
        var on = Kerf.Measurement.MeasureOperations.Distance(source, Kerf.Construction.ShapeFactory.VertexAt(p)).Value.Solutions[0].PointOnA;
        return (p - on).Dot(source.NormalAt(on)) * by > 0;
    }

    internal static string Name(Shape s)
    {
        var c = Bounds(s) is var b ? b.Center : default;
        string kind = s.Type == ShapeKind.Face ? ((Face)s).GeometryKind.ToString() : s.Type == ShapeKind.Edge ? ((Edge)s).GeometryKind.ToString() : "";
        return FormattableString.Invariant($"{kind}{s.Type}@({c.X:0.###}, {c.Y:0.###}, {c.Z:0.###})");
    }
}
