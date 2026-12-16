using System.Collections.Immutable;

namespace Kerf.Sketching;

public static partial class SketchingDiagnostics
{
    /// <summary>
    /// A tagged point or curve isn't on the <see cref="Kerf.Modeling.Curve"/> <see cref="SketchSolution.ToCurve(bool)"/>
    /// made (a warning): <c>sketching.tag-not-on-curve</c>. A point that is no curve's end, nor coincident with one (a
    /// circle's center, an ellipse's <c>major</c>, a spline's inner control points, a point entity on its own), has no
    /// vertex to carry its tag; a curve left out (reference geometry, one not asked for, one that collapsed) has no edge. Its
    /// ids are the tag, then the point or curve (decision 83006).
    /// </summary>
    public static DiagnosticCode TagNotOnCurve { get; } = new("sketching.tag-not-on-curve");
}

public sealed partial class ConstrainedSketch
{
    private static readonly ImmutableSortedDictionary<string, ImmutableArray<string>> NoTags =
        ImmutableSortedDictionary.Create<string, ImmutableArray<string>>(StringComparer.Ordinal);

    /// <summary>
    /// Each tagged point or curve (an entity's id, a point entity's id, or a point's path such as <c>"line1.end"</c>) with its
    /// tags, in ordinal order of both. A tag names geometry for other features to find, and is carried into the
    /// <see cref="Kerf.Modeling.Curve"/> a solution makes (<see cref="SketchSolution.ToCurve(bool)"/>) and from it into the
    /// faces <c>Operations.FindRegions</c> makes (decision 83006). Unlike an id, a tag may repeat: the same tag on a point of
    /// each of several sketches says those points correspond.
    /// </summary>
    public ImmutableSortedDictionary<string, ImmutableArray<string>> Tags => _tags;

    /// <summary>
    /// A sketch where each point or curve given carries <paramref name="tag"/> as well: a point as <c>"line1.end"</c> or a
    /// point entity's id, a curve as its id. A point or curve may carry many tags, and a tag be on many; tagging one again
    /// with a tag it has changes nothing.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="tag"/> or <paramref name="entitiesOrPoints"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text (1 to 32 letters, digits, '-' and '_',
    /// starting with a letter); nothing is given; or one given is no entity or point of the sketch (a constraint's id
    /// among them).</exception>
    public ConstrainedSketch Tag(string tag, params string[] entitiesOrPoints)
    {
        CheckTag(tag, nameof(tag));
        LayerArgumentNullException.ThrowIfNull(entitiesOrPoints);
        if (entitiesOrPoints.Length == 0)
            throw new LayerArgumentException("Nothing was given to tag.", nameof(entitiesOrPoints));
        var tags = _tags;
        foreach (var path in entitiesOrPoints)
        {
            CheckTaggable(path, nameof(entitiesOrPoints));
            var had = tags.TryGetValue(path, out var on) ? on : [];
            if (!had.Contains(tag, StringComparer.Ordinal))
                tags = tags.SetItem(path, [.. had.Add(tag).Order(StringComparer.Ordinal)]);
        }
        return With(tags);
    }

    /// <summary>
    /// A sketch where the points and curves given no longer carry <paramref name="tag"/>; given none, nothing does. Those
    /// without it are left as they are.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="tag"/> or <paramref name="entitiesOrPoints"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text, or one given is no entity or point of
    /// the sketch.</exception>
    public ConstrainedSketch Untag(string tag, params string[] entitiesOrPoints)
    {
        CheckTag(tag, nameof(tag));
        LayerArgumentNullException.ThrowIfNull(entitiesOrPoints);
        foreach (var path in entitiesOrPoints)
            CheckTaggable(path, nameof(entitiesOrPoints));
        var tags = _tags;
        foreach (var (path, on) in _tags)
        {
            if ((entitiesOrPoints.Length > 0 && !entitiesOrPoints.Contains(path, StringComparer.Ordinal)) || !on.Contains(tag, StringComparer.Ordinal))
                continue;
            var left = on.Remove(tag);
            tags = left.IsEmpty ? tags.Remove(path) : tags.SetItem(path, left);
        }
        return ReferenceEquals(tags, _tags) ? this : With(tags);
    }

    /// <summary>The tags on a point or curve (as <see cref="Tags"/> names it), none if it has none.</summary>
    internal ImmutableArray<string> TagsOf(string path) => _tags.TryGetValue(path, out var on) ? on : [];

    // The tags, but those on an entity's points or the entity itself, which is going
    private ImmutableSortedDictionary<string, ImmutableArray<string>> WithoutTagsOn(string id) =>
        _tags.RemoveRange(_tags.Keys.Where(k => k == id || k.StartsWith(id + ".", StringComparison.Ordinal)));

    private ConstrainedSketch With(ImmutableSortedDictionary<string, ImmutableArray<string>> tags) =>
        new(Frame, Entities, Constraints, _entityById, _constraintById, _structure, tags: tags, derived: _derived);

    // An entity's id (a curve or a point entity) or a point's path
    private void CheckTaggable(string path, string parameter)
    {
        LayerArgumentNullException.ThrowIfNull(path, parameter);
        if (_entityById.ContainsKey(path) || IsDerived(path))
            return;
        if (_constraintById.ContainsKey(path))
            throw new LayerArgumentException($"'{path}' is a constraint; a tag is put on a point or curve.", parameter);
        ResolvePoint(path, parameter);
    }

    /// <summary>
    /// Checks a tag's text: 1 to 32 letters (ASCII), digits, '-' and '_', starting with a letter, as Kerf.Modeling's tags
    /// (decision 83001). Case counts, and there is no '.', so a tag is never mistaken for a point's path.
    /// </summary>
    internal static void CheckTag(string tag, string parameter)
    {
        LayerArgumentNullException.ThrowIfNull(tag, parameter);
        if (tag.Length is 0 or > 32)
            throw new LayerArgumentException($"A tag is 1 to 32 characters long, not {tag.Length}: \"{tag}\".", parameter);
        if (!char.IsAsciiLetter(tag[0]))
            throw new LayerArgumentException($"A tag starts with a letter: \"{tag}\".", parameter);
        foreach (char c in tag)
            if (!(char.IsAsciiLetterOrDigit(c) || c is '-' or '_'))
                throw new LayerArgumentException($"A tag holds only letters, digits, '-' and '_': \"{tag}\" holds '{c}'.", parameter);
    }

    /// <summary>
    /// The points joined to each point by <c>Coincident</c> constraints, each point's path (a point entity by its id) mapped
    /// to every path of its group, itself among them: the sketch's own statement that they are one point.
    /// </summary>
    internal Dictionary<string, List<string>> CoincidentGroups()
    {
        var parent = new Dictionary<string, string>(StringComparer.Ordinal);
        string Find(string p)
        {
            while (parent.TryGetValue(p, out var up) && up != p)
                p = up;
            return p;
        }
        foreach (var c in Constraints)
        {
            if (c.Kind != SketchConstraintKind.Coincident || c.References.Length != 2)
                continue;
            string a = Find(c.References[0]), b = Find(c.References[1]);
            parent.TryAdd(a, a);
            parent.TryAdd(b, b);
            if (a != b)
                parent[string.CompareOrdinal(a, b) < 0 ? b : a] = string.CompareOrdinal(a, b) < 0 ? a : b;
        }
        var groups = new Dictionary<string, List<string>>(StringComparer.Ordinal);
        foreach (var p in parent.Keys.ToList())
        {
            var root = Find(p);
            if (!groups.TryGetValue(root, out var list))
                groups[root] = list = [];
            list.Add(p);
        }
        var of = new Dictionary<string, List<string>>(StringComparer.Ordinal);
        foreach (var list in groups.Values)
        {
            list.Sort(StringComparer.Ordinal);
            foreach (var p in list)
                of[p] = list;
        }
        return of;
    }
}
