using System.Collections.Immutable;
using System.Globalization;

namespace Kerf.Modeling;

public abstract partial class ModelShape
{
    // ---- Tags (decisions 3400 to 3404) ----

    /// <summary>
    /// The tags on this object's own vertices, edges and faces, in ordinal order: those put on it
    /// (<see cref="ModelShapeOperations.WithTag{T}(T, string, IEnumerable{IShape})"/>), those its sketch's points and curves
    /// carried into <see cref="Operations.FindRegions(IShape, Frame3D?)"/>, and those of an object it is a placed copy of.
    /// A tag names geometry for other features to find (<see cref="Tagged(string)"/>); unlike <see cref="Label"/>, the
    /// object's own name, it is on sub-shapes and may repeat. Empty for an object made by an operation from tagged ones,
    /// which doesn't carry them.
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
    /// <returns>
    /// The sub-shapes, never none; or a failure: <see cref="ModelingDiagnostics.TagNotCarried"/> where the tag is on an
    /// object this one was made from by an operation (a Boolean, a fillet, an extrusion, a mirror), as tags aren't carried
    /// through what operations build; else <see cref="ModelingDiagnostics.TagNotFound"/>, saying why where it is known (a
    /// curve <c>FindRegions</c> left out). The tag is the error's first id.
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
                $"The tag \"{tag}\" must name one {Kind(kind)} of this {GetType().Name}, and names {found.Count.ToString(CultureInfo.InvariantCulture)} {kinds}.")
            .WithIds(tag).WithValue("matches", found.Count).WithShapes(found));
    }

    /// <summary>The tags of this object that answer for it: none where its shape is new geometry since they were put on.</summary>
    internal TagTable? TagsHere => _tags is { } tags && tags.AnswersFor(_shape) ? tags : null;

    /// <summary>This object, <paramref name="from"/> with a mirroring placement made part of its geometry, with its tags: a
    /// placed copy keeps them, and this one's vertices, edges and faces are that one's, one for one in the same places of the
    /// same structure (decision 82904).</summary>
    internal ModelShape WithTagsMirroredFrom(ModelShape from, in Transform3D moved)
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
            var set = new HashSet<Shape>(keys.Select(k => tags.HereOf(_shape, k)), ShapeComparer.Same);
            var list = new List<Shape>();
            foreach (var of in (ShapeKind[])[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face])
                if (kind is null || kind == of)
                    list.AddRange(TopoUtil.Entities(_shape, of).Where(set.Contains));
            if (list.Count > 0)
            {
                found = new ShapeList<Shape>(list, this);
                return true;
            }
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
            error = Diagnostic.Error(ModelingDiagnostics.TagNotFound, $"The tag \"{tag}\" is on nothing of this {GetType().Name}: {why}").WithIds(tag);
            return false;
        }
        if ((_tags is { } stale && TagsHere is null && stale.Names.Contains(tag, StringComparer.Ordinal))
            || (!_tagSources.IsDefault && _tagSources.Any(t => t.Names.Contains(tag, StringComparer.Ordinal))))
        {
            error = Diagnostic.Error(ModelingDiagnostics.TagNotCarried,
                $"The tag \"{tag}\" is on an object this {GetType().Name} was made from by an operation that built new geometry; tags stay "
                + "on the object they were put on and its placed copies, and aren't carried through what operations build. Ask the "
                + "tagged object for it, or tag this one.").WithIds(tag);
            return false;
        }
        error = Diagnostic.Error(ModelingDiagnostics.TagNotFound,
            TagsHere is { Placed.Count: > 0 } has
                ? $"No {(kind is { } k ? Kind(k) : "vertex, edge or face")} of this {GetType().Name} carries the tag \"{tag}\"; its tags are {string.Join(", ", has.Placed.Keys.Select(t => $"\"{t}\""))}."
                : $"No {(kind is { } k2 ? Kind(k2) : "vertex, edge or face")} of this {GetType().Name} carries the tag \"{tag}\": it has no tags."
                  + (TagsHere?.UntaggedWhy is { } untagged ? " " + untagged : "")).WithIds(tag);
        return false;
    }

    /// <summary>
    /// The points carrying <paramref name="tag"/> (decision 3416): its tagged vertices first, in the order
    /// <see cref="Vertices()"/> gives them, then the points along edges it is on that are no vertex (a sketch's points at a
    /// fraction, <c>WithTag(tag, edge, fraction)</c>), in the order tagged. A loft reads a section's tagged points by this.
    /// </summary>
    /// <returns>The points, never none; or a failure as <see cref="Tagged(string)"/>'s: <see cref="ModelingDiagnostics.TagNotFound"/>
    /// where the tag is on no vertex or point (saying what it is on), <see cref="ModelingDiagnostics.TagNotCarried"/>.</returns>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text.</exception>
    public Result<ImmutableArray<TaggedPoint>> TaggedPoints(string tag)
    {
        TagTable.Checked(tag, nameof(tag));
        var points = ImmutableArray.CreateBuilder<TaggedPoint>();
        if (TagsHere is { } tags)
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
                $"The tag \"{tag}\" must name one point of this {GetType().Name}, and names {points.Length.ToString(CultureInfo.InvariantCulture)}.")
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
        var table = _tags is { } own && own.AnswersFor(_shape) ? own : TagTable.Empty;
        var sources = _tagSources;
        if (_tags is { } stale && !stale.AnswersFor(_shape))
            sources = AddSource(sources, stale);
        var on = sub.As<Edge>();
        var copy = (ModelShape)MemberwiseClone();
        copy._tags = table.WithMark(_shape, tag, sub, fraction, ReferencePoints.Walk.PointOf(on, fraction));
        copy._tagSources = sources;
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
        var table = _tags is { } own && own.AnswersFor(_shape) ? own : TagTable.Empty;
        var sources = _tagSources;
        // A table this object no longer answers for is of what it was made from: not carried, as before
        if (_tags is { } stale && !stale.AnswersFor(_shape))
            sources = AddSource(sources, stale);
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
        copy._tagSources = sources;
        return copy;
    }

    /// <summary>A copy without <paramref name="tag"/>, or this object if it hasn't the tag.</summary>
    internal ModelShape WithoutTagCore(string tag)
    {
        TagTable.Checked(tag, nameof(tag));
        if (TagsHere is not { } tags || !tags.Names.Contains(tag, StringComparer.Ordinal))
            return this;
        // Noted as removed, so the object's own table answers for it, not the tables of what it was made from (which a region
        // step keeps), as it would if it had never been carried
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
    /// The tags of this object after the step that made it, which took in the tagged objects <paramref name="taken"/>
    /// (decision 3402): its own tags where its shape is still the one they were put on, or a placement of it; else those of
    /// the one object taken in whose shape it is (an operation that gave back what it was given); else none, and every tag
    /// of what it was made from is refused as not carried. Changes this object: called as it is made.
    /// </summary>
    private protected void TagsAfter(IReadOnlyList<ModelShape> taken)
    {
        if (taken.Count == 0 && _tags is null)
            return;
        var sources = _tagSources;
        foreach (var input in taken)
        {
            if (input._tags is { } tags)
                sources = AddSource(sources, tags);
            if (!input._tagSources.IsDefault)
                foreach (var source in input._tagSources)
                    sources = AddSource(sources, source);
        }
        TagTable? own = null;
        if (_tags is { } mine)
        {
            if (mine.AnswersFor(_shape))
                own = mine;
            else
                sources = AddSource(sources, mine);
        }
        else
        {
            // What an operation gave back unchanged is what it was given, tags and all, as carrying them through its record
            // later would give; given two objects of that shape with different tags, which to keep isn't known, so neither
            var same = taken.Select(t => t._tags).OfType<TagTable>().Where(t => t.AnswersFor(_shape)).Distinct(ReferenceEqualityComparer.Instance).ToList();
            if (same.Count == 1)
                own = (TagTable)same[0]!;
        }
        _tags = own;
        _tagSources = sources.IsDefault ? sources : [.. sources.Where(s => !ReferenceEquals(s, own))];
        if (!_tagSources.IsDefault && _tagSources.IsEmpty)
            _tagSources = default;
    }

    /// <summary>This object, or a copy of it, with its tags as the step that made it leaves them (<see cref="TagsAfter"/>).</summary>
    internal ModelShape TagsAfterStep(IReadOnlyList<ModelShape> taken)
    {
        if (taken.Count == 0 && (_tags is null || _tags.AnswersFor(_shape)))
            return this;
        var copy = (ModelShape)MemberwiseClone();
        copy.TagsAfter(taken);
        return copy._tags == _tags && copy._tagSources == _tagSources ? this : copy;
    }

    private static ImmutableArray<TagTable> AddSource(ImmutableArray<TagTable> sources, TagTable table)
    {
        if (table.IsBare)
            return sources;   // names no tag: nothing to refuse
        if (sources.IsDefault)
            return [table];
        foreach (var s in sources)
            if (ReferenceEquals(s, table))
                return sources;
        return sources.Add(table);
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
