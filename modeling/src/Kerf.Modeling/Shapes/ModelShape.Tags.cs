using System.Collections.Immutable;
using System.Globalization;

namespace Kerf.Modeling;

public abstract partial class ModelShape
{
    // ---- Tags (decisions 3400 to 3404) ----

    /// <summary>
    /// The tags on this object's own vertices, edges and faces, in ordinal order: those put on it
    /// (<see cref="ModelShapeOperations.WithTag{T}(T, string, IEnumerable{IShape})"/>), those its sketch's points and curves
    /// carried into <see cref="Operations.FindRegions(IShape, Frame3D?)"/>, and those of the objects it was made from that are
    /// on something of it still (<see cref="Tagged(string)"/>). A tag marks geometry for other features to find; unlike
    /// <see cref="Label"/>, the object's own name, it is on sub-shapes and may repeat.
    /// </summary>
    public ImmutableSortedSet<string> Tags =>
        ImmutableSortedSet.CreateRange(StringComparer.Ordinal, TagsHere is { } tags ? tags.Placed.Keys.Concat(tags.Marks.Keys) : []);

    /// <summary>The tags <paramref name="subShape"/>, a vertex, edge or face of this object, carries, in ordinal order.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="subShape"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="subShape"/> isn't a vertex, edge or face of this object.</exception>
    public ImmutableArray<string> TagsOf(IShape subShape)
    {
        var sub = OwnSubShape(subShape, nameof(subShape));
        if (TagsHere is not { } tags)
            return [];
        var key = tags.KeyOf(_shape, sub);
        return [.. tags.Placed.Where(p => p.Value.Any(k => k.IsSame(key))).Select(p => p.Key)];
    }

    /// <summary>
    /// The vertices, edges and faces of this object carrying <paramref name="tag"/>: its vertices first, then its edges, then
    /// its faces, each in the order <see cref="Vertices()"/>, <see cref="Edges()"/> and <see cref="Faces()"/> give them.
    /// </summary>
    /// <remarks>
    /// An operation's result has the tags of what it was made from, by the operation's own record of what became of each
    /// sub-shape, never by where things lie (decision 77001). A face a cut trims or splits keeps its tag on every piece; one
    /// merged from two has the tags of both; and what an operation makes of an edge or vertex has its tag too: the side of an
    /// extrusion is <c>TaggedFace("front")</c> where its profile's edge was tagged "front", and a fillet's round has the tag
    /// of the edge it rounds.
    /// </remarks>
    /// <returns>
    /// The sub-shapes, never none; or a failure: <see cref="ModelingDiagnostics.TagUnknown"/> where a step doesn't say for
    /// certain what became of something with the tag, the pieces that are known being the error's shapes; else
    /// <see cref="ModelingDiagnostics.TagNotFound"/>, saying which step left nothing of what had it, where one did. The tag is
    /// the error's first id.
    /// </returns>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text (1 to 32 letters, digits, '-' and '_',
    /// starting with a letter).</exception>
    public Result<ShapeList<Shape>> Tagged(string tag) =>
        TryTagged(TagTable.Checked(tag, nameof(tag)), null, out var found, out var error) ? Result<ShapeList<Shape>>.Success(found) : Result<ShapeList<Shape>>.Failure(error);

    /// <summary>The one vertex of this object carrying <paramref name="tag"/>.</summary>
    /// <returns>
    /// The vertex; or a failure: <see cref="ModelingDiagnostics.TagAmbiguous"/> where two or more do (they are its shapes, and
    /// their number its <c>matches</c> value), or as <see cref="Tagged(string)"/> fails where none does.
    /// </returns>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
    public Result<Vertex> TaggedVertex(string tag) => TaggedOne<Vertex>(tag, ShapeKind.Vertex);

    /// <summary>The one edge of this object carrying <paramref name="tag"/> (see <see cref="TaggedVertex(string)"/>).</summary>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
    public Result<Edge> TaggedEdge(string tag) => TaggedOne<Edge>(tag, ShapeKind.Edge);

    /// <summary>The one face of this object carrying <paramref name="tag"/> (see <see cref="TaggedVertex(string)"/>).</summary>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
    public Result<Face> TaggedFace(string tag) => TaggedOne<Face>(tag, ShapeKind.Face);

    private Result<T> TaggedOne<T>(string tag, ShapeKind kind) where T : struct, IShape<T>
    {
        if (!TryTagged(TagTable.Checked(tag, nameof(tag)), kind, out var found, out var error))
            return Result<T>.Failure(error);
        if (found.Count == 1)
            return Result<T>.Success(found[0].As<T>());
        string kinds = Kinds(kind);
        return Result<T>.Failure(Diagnostic.Error(ModelingDiagnostics.TagAmbiguous,
                $"The tag \"{tag}\" must be on one {Kind(kind)} of this {GetType().Name}, and is on {found.Count.ToString(CultureInfo.InvariantCulture)} {kinds}.")
            .WithIds(tag).WithValue("matches", found.Count).WithShapes(found));
    }

    /// <summary>The tags of this object that answer for it: none where its shape is new geometry since they were put on.</summary>
    internal TagTable? TagsHere => _tags is { } tags && tags.AnswersFor(_shape) ? tags : null;

    /// <summary>This object, <paramref name="from"/> with its geometry transformed (a mirror, a scale, a turn), with its tags:
    /// this one's vertices, edges and faces are that one's, one for one in the same places of the same structure (decisions
    /// 3659 and 77001).</summary>
    internal ModelShape WithTagsCopiedFrom(ModelShape from, in Transform3D moved)
    {
        if (from.TagsHere is not { } tags)
            return this;
        if (ImagesOf(from._shape, _shape) is not { } images)
            return this;
        var copy = (ModelShape)MemberwiseClone();
        copy._tags = tags.Copied(from._shape, images, _shape, moved);
        return copy;
    }

    /// <summary>Each sub-shape of a shape, itself included, to the one in its place in a mirrored copy; null where the two
    /// aren't built alike.</summary>
    internal static Dictionary<Shape, Shape>? ImagesOf(Shape from, Shape copy)
    {
        var images = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        return Pair(from, copy) ? images : null;

        bool Pair(Shape given, Shape made)
        {
            if (given.Type != made.Type)
                return false;
            if (!images.TryAdd(given, made))
                return true;
            var (g, m) = (given.ChildShapes(), made.ChildShapes());
            return g.Count == m.Count && g.Zip(m).All(p => Pair(p.First, p.Second));
        }
    }

    /// <summary>
    /// The sub-shapes carrying <paramref name="tag"/> (of <paramref name="kind"/> only, if given), in this object's order;
    /// or, where there are none, the error saying why (decision 3403: the whole object of that kind is asked, whatever a
    /// selector's earlier steps narrowed).
    /// </summary>
    internal bool TryTagged(string tag, ShapeKind? kind, out ShapeList<Shape> found, out Diagnostic error)
    {
        found = new ShapeList<Shape>([], this);
        error = null!;
        // What isn't told of it is said before what is: a list that may be short would be taken for the whole (decision 77002)
        if (UntoldTags is { } untold && untold.Unknown.TryGetValue(tag, out var notTold))
        {
            var known = TagsHere is { } own && own.Placed.TryGetValue(tag, out var some) ? InOrder(own, some, kind) : [];
            error = Diagnostic.Error(ModelingDiagnostics.TagUnknown,
                $"The tag \"{tag}\" can't be found for certain on this {GetType().Name}: {notTold}. "
                + (known.Count > 0 ? $"What is known to have it is this diagnostic's {known.Count.ToString(CultureInfo.InvariantCulture)} {(known.Count == 1 ? "shape" : "shapes")}. " : "")
                + "Tag this one again to find it.").WithIds(tag).WithShapes(known);
            return false;
        }
        // On points along edges only (decision 3416): no sub-shape carries it, and TaggedPoints finds them
        if (TagsHere is { } marked && !marked.Placed.ContainsKey(tag) && marked.Marks.TryGetValue(tag, out var marks))
        {
            error = Diagnostic.Error(ModelingDiagnostics.TagNotFound,
                $"The tag \"{tag}\" is on no {(kind is { } asked ? Kind(asked) : "vertex, edge or face")} of this {GetType().Name}: it is on "
                + $"{marks.Length.ToString(CultureInfo.InvariantCulture)} {(marks.Length == 1 ? "point" : "points")} along {(marks.Length == 1 ? "an edge" : "edges")}, "
                + "which aren't vertices; TaggedPoints finds them.").WithIds(tag);
            return false;
        }
        if (TagsHere is { } tags && tags.Placed.TryGetValue(tag, out var keys))
        {
            var list = InOrder(tags, keys, kind);
            if (list.Count > 0)
            {
                found = new ShapeList<Shape>(list, this);
                return true;
            }
            var set = new HashSet<Shape>(keys.Select(k => tags.HereOf(_shape, k)), ShapeComparer.Same);
            var counts = string.Join(" and ", ((ShapeKind[])[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face])
                .Select(k => (k, n: TopoUtil.Entities(_shape, k).Count(set.Contains))).Where(c => c.n > 0)
                .Select(c => $"{c.n.ToString(CultureInfo.InvariantCulture)} {(c.n == 1 ? Kind(c.k) : Kinds(c.k))}"));
            error = Diagnostic.Error(ModelingDiagnostics.TagNotFound,
                counts.Length > 0
                    ? $"The tag \"{tag}\" is on no {(kind is { } asked ? Kind(asked) : "vertex, edge or face")} of this {GetType().Name}: it is on {counts}."
                    : $"The tag \"{tag}\" is on nothing of this {GetType().Name} as it is now.").WithIds(tag);
            return false;
        }
        if (TagsHere is { } lostIn && lostIn.Lost.TryGetValue(tag, out var why))
        {
            error = Diagnostic.Error(ModelingDiagnostics.TagNotFound, $"The tag \"{tag}\" is on nothing of this {GetType().Name}: {why}.").WithIds(tag);
            return false;
        }
        error = Diagnostic.Error(ModelingDiagnostics.TagNotFound,
            TagsHere is { Placed.Count: > 0 } has
                ? $"No {(kind is { } k ? Kind(k) : "vertex, edge or face")} of this {GetType().Name} carries the tag \"{tag}\"; its tags are {string.Join(", ", has.Placed.Keys.Select(t => $"\"{t}\""))}."
                : $"No {(kind is { } k2 ? Kind(k2) : "vertex, edge or face")} of this {GetType().Name} carries the tag \"{tag}\": it has no tags."
                  + (TagsHere is { UntaggedWhy: { } untagged, Placed.IsEmpty: true, Marks.IsEmpty: true } ? " " + untagged : "")).WithIds(tag);
        return false;
    }

    // The sub-shapes keyed, of the kind asked, in this object's order: vertices, edges, faces
    private List<Shape> InOrder(TagTable tags, ImmutableArray<Shape> keys, ShapeKind? kind)
    {
        var set = new HashSet<Shape>(keys.Select(k => tags.HereOf(_shape, k)), ShapeComparer.Same);
        var list = new List<Shape>();
        foreach (var of in (ShapeKind[])[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face])
            if (kind is null || kind == of)
                list.AddRange(TopoUtil.Entities(_shape, of).Where(set.Contains));
        return list;
    }

    // The tags as this object answers for them: its own; or, for a copy made around new geometry by something that says nothing
    // of them (its table is of the shape before), every one of them unknown
    private TagTable? UntoldTags => _tags is { } tags && !tags.AnswersFor(_shape) ? TagTable.On(_shape).WithUntold(tags, "", main: false) : _tags;

    /// <summary>
    /// The points carrying <paramref name="tag"/> (decision 3416): its tagged vertices first, in the order
    /// <see cref="Vertices()"/> gives them, then the points along edges it is on that are no vertex (a sketch's points at a
    /// fraction, <c>WithTag(tag, edge, fraction)</c>), in the order tagged. A loft reads a section's tagged points by this.
    /// </summary>
    /// <returns>The points, never none; or a failure as <see cref="Tagged(string)"/>'s: <see cref="ModelingDiagnostics.TagNotFound"/>
    /// where the tag is on no vertex or point (saying what it is on), or <see cref="ModelingDiagnostics.TagUnknown"/>.</returns>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
    public Result<ImmutableArray<TaggedPoint>> TaggedPoints(string tag)
    {
        TagTable.Checked(tag, nameof(tag));
        var points = ImmutableArray.CreateBuilder<TaggedPoint>();
        if (TagsHere is { } tags && !tags.Unknown.ContainsKey(tag))
        {
            if (tags.Placed.ContainsKey(tag) && TryTagged(tag, ShapeKind.Vertex, out var vertices, out _))
                foreach (var vertex in vertices)
                {
                    var v = vertex.As<Vertex>();
                    points.Add(new TaggedPoint(v.Point, v, null, null));
                }
            if (tags.Marks.TryGetValue(tag, out var marks))
                foreach (var key in marks)
                {
                    var mark = tags.HereOf(_shape, key);
                    points.Add(new TaggedPoint(mark.Point, null, mark.Edge.As<Edge>(), mark.Fraction));
                }
        }
        if (points.Count > 0)
            return Result<ImmutableArray<TaggedPoint>>.Success(points.ToImmutable());
        TryTagged(tag, ShapeKind.Vertex, out _, out var error);
        return Result<ImmutableArray<TaggedPoint>>.Failure(error);
    }

    /// <summary>The one point carrying <paramref name="tag"/>: a vertex, or a point along an edge (see <see cref="TaggedPoints"/>).</summary>
    /// <returns>The point; or a failure: <see cref="ModelingDiagnostics.TagAmbiguous"/> where two or more do (value
    /// <c>matches</c>), or as <see cref="TaggedPoints"/> fails.</returns>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
    public Result<TaggedPoint> TaggedPoint(string tag)
    {
        var all = TaggedPoints(tag);
        if (!all.TryGetValue(out var points))
            return Result<TaggedPoint>.Failure(all.Diagnostics);
        if (points.Length == 1)
            return Result<TaggedPoint>.Success(points[0]);
        return Result<TaggedPoint>.Failure(Diagnostic.Error(ModelingDiagnostics.TagAmbiguous,
                $"The tag \"{tag}\" must be on one point of this {GetType().Name}, and is on {points.Length.ToString(CultureInfo.InvariantCulture)}.")
            .WithIds(tag).WithValue("matches", points.Length));
    }

    /// <summary>A copy with <paramref name="tag"/> on the point at <paramref name="fraction"/> along <paramref name="edge"/> (decision 3416).</summary>
    internal ModelShape WithMarkCore(string tag, IShape edge, double fraction, string paramName)
    {
        TagTable.Checked(tag, nameof(tag));
        ReferencePoints.CheckFraction(fraction, nameof(fraction));
        var sub = OwnSubShape(edge, paramName);
        if (sub.Type != ShapeKind.Edge)
            throw new LayerArgumentException("A point at a fraction is put on an edge.", paramName);
        var table = UntoldTags ?? TagTable.Empty;
        var on = sub.As<Edge>();
        var copy = (ModelShape)MemberwiseClone();
        copy._tags = table.WithMark(_shape, tag, sub, fraction, ReferencePoints.Walk.PointOf(on, fraction));
        return copy;
    }

    private static string Kind(ShapeKind kind) => kind switch { ShapeKind.Vertex => "vertex", ShapeKind.Edge => "edge", _ => "face" };

    private static string Kinds(ShapeKind kind) => kind switch { ShapeKind.Vertex => "vertices", ShapeKind.Edge => "edges", _ => "faces" };

    /// <summary>A vertex, edge or face of this object, as given; else the argument's misuse.</summary>
    private Shape OwnSubShape(IShape subShape, string paramName)
    {
        LayerArgumentNullException.ThrowIfNull(subShape, paramName);
        var sub = subShape.AsShape();
        if (sub.IsDefault || sub.Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face))
            throw new LayerArgumentException($"A tag is put on a vertex, edge or face, not a {TopoUtil.KindName(sub).ToLowerInvariant()}.", paramName);
        if (this.IsEmpty || !TopoUtil.Entities(_shape, sub.Type).Any(s => s.IsSame(sub)))
            throw new LayerArgumentException($"The {Kind(sub.Type)} isn't one of this {GetType().Name}'s (as it is now, where it is placed).", paramName);
        return sub;
    }

    /// <summary>A copy with the tags given added (each a tag and a vertex, edge or face of this object).</summary>
    internal ModelShape WithTagsCore(IEnumerable<(string Tag, IShape SubShape)> tags, string paramName)
    {
        LayerArgumentNullException.ThrowIfNull(tags, paramName);
        var table = UntoldTags ?? TagTable.Empty;
        bool any = false;
        foreach (var (tag, subShape) in tags)
        {
            TagTable.Checked(tag, paramName);
            table = table.With(_shape, tag, [OwnSubShape(subShape, paramName)]);
            any = true;
        }
        if (!any)
            throw new LayerArgumentException("Nothing was given to tag.", paramName);
        var copy = (ModelShape)MemberwiseClone();
        copy._tags = table;
        return copy;
    }

    /// <summary>A copy without <paramref name="tag"/>, or this object if it hasn't the tag.</summary>
    internal ModelShape WithoutTagCore(string tag)
    {
        TagTable.Checked(tag, nameof(tag));
        if (TagsHere is not { } tags || !tags.All.Contains(tag, StringComparer.Ordinal))
            return this;
        // Noted as removed, so that asking for it says so
        var copy = (ModelShape)MemberwiseClone();
        copy._tags = tags.Without(tag).WithLost(tag, "it was removed (WithoutTag)");
        return copy;
    }

    /// <summary>A copy holding <paramref name="table"/> as its own tags (an operation that carries them: the region steps).</summary>
    internal ModelShape WithTagTable(TagTable table)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy._tags = table;
        return copy;
    }

    /// <summary>
    /// The edges and vertices a clean must keep so that what has a tag stays itself (decision 77003): every tagged edge and
    /// vertex; each edge between two faces of different tags, which keeps the faces apart; and each vertex where two edges of
    /// different tags run on into each other. None where nothing has a tag.
    /// </summary>
    internal ImmutableArray<Shape> KeptByTags()
    {
        if (TagsHere is not { } tags || tags.Placed.IsEmpty && tags.Marks.IsEmpty)
            return [];
        // Each sub-shape's tags, as one text: tags hold no space
        var tagged = new Dictionary<Shape, string>(ShapeComparer.Same);
        var kept = new HashSet<Shape>(ShapeComparer.Same);
        var list = ImmutableArray.CreateBuilder<Shape>();
        void Keep(Shape shape)
        {
            if (kept.Add(shape))
                list.Add(shape);
        }
        foreach (var (tag, keys) in tags.Placed)
            foreach (var key in keys)
            {
                var sub = tags.HereOf(_shape, key);
                tagged[sub] = tagged.TryGetValue(sub, out var had) ? $"{had} {tag}" : tag;
                if (sub.Type != ShapeKind.Face)
                    Keep(sub);
            }
        // A mark's edge mustn't go; it may join the next, which then holds the point
        foreach (var mark in tags.Marks.Values.SelectMany(m => m))
            Keep(tags.HereOf(_shape, mark).Edge);
        string TagsAt(Shape sub) => tagged.TryGetValue(sub, out var all) ? all : "";
        bool faces = tagged.Keys.Any(k => k.Type == ShapeKind.Face), edges = tagged.Keys.Any(k => k.Type == ShapeKind.Edge);
        if (!faces && !edges)
            return list.ToImmutable();
        var graph = Kerf.Topology.ShapeGraph.Of(_shape);
        if (faces)
            foreach (var edge in graph.OfType(ShapeKind.Edge))
                if (graph.Ancestors(edge, ShapeKind.Face).Select(TagsAt).Distinct(StringComparer.Ordinal).Count() > 1)
                    Keep(edge);
        if (edges)
            foreach (var vertex in graph.OfType(ShapeKind.Vertex))
            {
                var at = graph.Ancestors(vertex, ShapeKind.Edge).Distinct(ShapeComparer.Same).Where(e => !((Edge)e).IsDegenerate).ToList();
                if (at.Any(a => at.Any(b => TagsAt(a) != TagsAt(b) && RunOn((Edge)a, (Edge)b, ((Vertex)vertex).Point))))
                    Keep(vertex);
            }
        return list.ToImmutable();
    }

    // Whether two edges might be one through the point they meet at: their directions there within about 6° of one line. Taking
    // more for one than a clean would merge only keeps a vertex it would have kept
    private static bool RunOn(Edge a, Edge b, Point3D at)
    {
        Vector3D? Way(Edge edge)
        {
            double t = edge.PositionAt(0).DistanceTo(at) <= edge.PositionAt(1).DistanceTo(at) ? 0 : 1;
            var way = edge.TangentAt(t);
            return way.Magnitude > 0 ? way : null;
        }
        return Way(a) is not { } u || Way(b) is not { } v || u.Cross(v).Magnitude <= 0.1 * u.Magnitude * v.Magnitude;
    }

    /// <summary>
    /// The tags of the objects an operation was given, on this, what it made, by its record (<see cref="TagTable.Carried"/>).
    /// Changes this object: called as it is made. Objects without tags cost a look at each input.
    /// </summary>
    private void CarryTags(ModelHistory? record, string step, TagTrust trust, Transform3D? moved)
    {
        if (HistoryLog.Current is not { } log)
            return;
        List<TagTable.Source>? tagged = null;
        foreach (var input in log.Inputs)
            if (input._tags is { IsBare: false } tags)
                (tagged ??= []).Add(new(input._shape, tags, !log.IsTool(input)));
        if (tagged is not null)
        {
            // A tool's tag goes only to what the tool made (decision 77007)
            List<Shape>? cut = step == "Cut" && tagged.Any(t => !t.Main) ? [.. log.Inputs.Where(i => !log.IsTool(i)).Select(i => i._shape)] : null;
            _tags = Carried(tagged, _shape, record, step, trust, moved, cut);
        }
    }

    // TagTable.Carried, quietly: what looking at the result says of its own measuring is no warning of the operation's
    private static TagTable Carried(List<TagTable.Source> tagged, Shape result, ModelHistory? record, string step, TagTrust trust, Transform3D? moved,
                                    List<Shape>? cut = null)
    {
        using var quiet = WarningLog.Trying();
        return TagTable.Carried(tagged, result, record, step, trust, moved, cut);
    }

    /// <summary>Nothing, as what the step <paramref name="step"/> made of the objects its log was given: their tags are lost.</summary>
    internal ModelShape NothingLeftBy(string step)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy.CarryTags(null, step, TagTrust.Sure, null);
        return copy;
    }

    /// <summary>
    /// The tags of this object after the step that made it, which took in the tagged objects <paramref name="taken"/>
    /// (decision 77001): its own, where the step carried them (<see cref="MadeBy(ModelHistory?, CreditRule, string, IEnumerable{Shape}?, TagTrust, ModelHistory?, Transform3D?)"/>)
    /// or its shape is still the one they were put on; else those of the one object taken in whose shape it is (an operation
    /// that gave back what it was given). Whatever has a tag among the rest is unknown on this one: the step recorded nothing
    /// of it. Changes this object: called as it is made.
    /// </summary>
    private protected void TagsAfter(IReadOnlyList<ModelShape> taken)
    {
        if (taken.Count == 0 && _tags is null)
            return;
        var own = TagsHere;
        // What an operation gave back unchanged is what it was given, tags and all; given two objects of that shape with
        // different tags, which to keep isn't known, so neither
        if (_tags is null && taken.Select(t => t._tags).OfType<TagTable>().Where(t => t.AnswersFor(_shape)).Distinct(ReferenceEqualityComparer.Instance).ToList() is [TagTable same])
            own = same;
        // A step that carried tags, or was given none, has said what it works on: what else it took in (a path, a face to
        // extrude up to) is unknown without a warning
        bool main = _lineage is null;
        foreach (var other in taken.Select(t => t._tags).Prepend(_tags))
            if (other is { IsBare: false } && own?.Heard(other) != true && own?.HeardAllOf(other) != true)
                own = (own ?? TagTable.On(_shape)).WithUntold(other, "", main);
        _tags = own;
    }

    /// <summary>
    /// <see cref="TagsAfter"/> for an object built by a constructor (an assembly of tagged parts): with no step round it, no
    /// one is warned that a tag is unknown on it. Asking for one still says so.
    /// </summary>
    private protected void TagsAsBuilt(IReadOnlyList<ModelShape> taken)
    {
        TagsAfter(taken);
        if (_tags is { } tags && !WarningLog.IsCarried)
            _tags = tags.Settled();
    }

    /// <summary>
    /// This object, or a copy of it, with its tags as the step that made it leaves them (<see cref="TagsAfter"/>). As the
    /// outermost step ends (<paramref name="warn"/> given), its caller is warned of the tags lost or unknown.
    /// </summary>
    internal ModelShape TagsAfterStep(IReadOnlyList<ModelShape> taken, Action<Diagnostic>? warn)
    {
        if (taken.Count == 0 && _tags is null)
            return this;
        var copy = (ModelShape)MemberwiseClone();
        copy.TagsAfter(taken);
        if (warn is not null && copy._tags is { } tags)
        {
            foreach (var warning in tags.Warnings())
                warn(warning);
            copy._tags = tags.Settled();
        }
        return copy._tags == _tags ? this : copy;
    }
}

/// <summary>
/// A point a tag is on (<see cref="ModelShape.TaggedPoints(string)"/>; decision 3416): a vertex of the object, or a point
/// along one of its edges that is no vertex.
/// </summary>
/// <param name="Point">Where it is.</param>
/// <param name="Vertex">The vertex, where it is one; else null.</param>
/// <param name="Edge">The object's edge it lies along, where it is no vertex; else null.</param>
/// <param name="Fraction">The fraction of <paramref name="Edge"/>'s arc length from its start, as it runs, where it is no
/// vertex; else null.</param>
public sealed record TaggedPoint(Point3D Point, Vertex? Vertex, Edge? Edge, double? Fraction);
