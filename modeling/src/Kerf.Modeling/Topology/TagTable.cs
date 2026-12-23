using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// The tags put on an object's vertices, edges and faces (decision 3401): each tag with the sub-shapes carrying it, keyed
/// where they were in <see cref="Root"/>, the shape the table was made on. It answers only for that shape or a placement of
/// it (the same topology), mapping its keys by the difference of placements, as an object's history is mapped; a copy of
/// the object around new geometry holds a table it no longer answers from, so tags are never carried by accident through
/// the many ways an object is copied. Immutable, and safe to share between threads.
/// </summary>
internal sealed class TagTable
{
    internal static TagTable Empty { get; } = new(default, ImmutableSortedDictionary.Create<string, ImmutableArray<Shape>>(StringComparer.Ordinal),
                                                  ImmutableSortedDictionary.Create<string, string>(StringComparer.Ordinal));

    private static readonly ImmutableSortedDictionary<string, ImmutableArray<Mark>> NoMarks =
        ImmutableSortedDictionary.Create<string, ImmutableArray<Mark>>(StringComparer.Ordinal);

    private TagTable(Shape root, ImmutableSortedDictionary<string, ImmutableArray<Shape>> placed, ImmutableSortedDictionary<string, string> lost,
                     string? untaggedWhy = null, ImmutableSortedDictionary<string, ImmutableArray<Mark>>? marks = null)
    {
        Root = root;
        Placed = placed;
        Lost = lost;
        UntaggedWhy = untaggedWhy;
        Marks = marks ?? NoMarks;
    }

    /// <summary>
    /// A tagged point along an edge that is no vertex (decision 3416): the edge as the table keys it, the fraction of its
    /// arc length from its start as it runs, and the point, where it is in the table's root.
    /// </summary>
    internal readonly record struct Mark(Shape Edge, double Fraction, Point3D Point);

    /// <summary>Each tag on points along edges (marks), with them, in the order tagged (decision 3416).</summary>
    internal ImmutableSortedDictionary<string, ImmutableArray<Mark>> Marks { get; }

    /// <summary>
    /// A table of no tags on <paramref name="root"/>, saying why the object has none where tags may be expected: an operation
    /// given kernel edges, which carry none, where it carries the tags of objects (decision 3404).
    /// </summary>
    internal static TagTable Untagged(Shape root, string why) => new(root, Empty.Placed, Empty.Lost, why);

    /// <summary>Why the object has no tags, where that is worth saying; null otherwise.</summary>
    internal string? UntaggedWhy { get; }

    /// <summary>Whether the table names no tag: it can't refuse or give one, only say <see cref="UntaggedWhy"/>.</summary>
    internal bool IsBare => Placed.IsEmpty && Lost.IsEmpty && Marks.IsEmpty;

    /// <summary>The shape the table was made on: its keys are its sub-shapes, where they were in it.</summary>
    internal Shape Root { get; }

    /// <summary>Each tag on something, with the sub-shapes carrying it (keys), each once, in the order tagged.</summary>
    internal ImmutableSortedDictionary<string, ImmutableArray<Shape>> Placed { get; }

    /// <summary>Each tag the object's maker gave that is on nothing of it, with why (a curve <c>FindRegions</c> left out).</summary>
    internal ImmutableSortedDictionary<string, string> Lost { get; }

    /// <summary>Every tag the table names, on something or lost.</summary>
    internal IEnumerable<string> Names => Placed.Keys.Concat(Marks.Keys.Where(k => !Placed.ContainsKey(k))).Concat(Lost.Keys);

    /// <summary>Whether the table answers for an object holding <paramref name="shape"/>: its root, or a placement of it.</summary>
    internal bool AnswersFor(Shape shape) => !shape.IsDefault && !Root.IsDefault && shape.SharesGeometryWith(Root);

    /// <summary>A sub-shape of an object holding <paramref name="here"/>, as the table keys it.</summary>
    internal Shape KeyOf(Shape here, Shape sub) =>
        TopoUtil.IsSamePlacement(Root.Placement, here.Placement) ? sub : sub.Moved(Root.Placement.Multiplied(here.Placement.Inverted()));

    /// <summary>A key, as the sub-shape it is of an object holding <paramref name="here"/>.</summary>
    internal Shape HereOf(Shape here, Shape key) =>
        TopoUtil.IsSamePlacement(Root.Placement, here.Placement) ? key : key.Moved(here.Placement.Multiplied(Root.Placement.Inverted()));

    /// <summary>A mark as it is on an object holding <paramref name="here"/>: its edge and point placed there.</summary>
    internal Mark HereOf(Shape here, Mark mark) =>
        TopoUtil.IsSamePlacement(Root.Placement, here.Placement) ? mark
            : new Mark(HereOf(here, mark.Edge), mark.Fraction, mark.Point.Transformed(here.Placement.Multiplied(Root.Placement.Inverted()).Transform));

    /// <summary>
    /// The table with <paramref name="tag"/> on the point at <paramref name="fraction"/> along <paramref name="edge"/>, an
    /// edge of an object holding <paramref name="here"/>, where the point is <paramref name="point"/>: rooted there if this
    /// table doesn't answer for it. A mark already there (the same edge and fraction) is kept once.
    /// </summary>
    internal TagTable WithMark(Shape here, string tag, Shape edge, double fraction, Point3D point)
    {
        var table = AnswersFor(here) ? this : new TagTable(here, Empty.Placed, Empty.Lost);
        var key = table.KeyOf(here, edge);
        var atRoot = TopoUtil.IsSamePlacement(table.Root.Placement, here.Placement) ? point
            : point.Transformed(table.Root.Placement.Multiplied(here.Placement.Inverted()).Transform);
        var marks = table.Marks.TryGetValue(tag, out var had) ? had : [];
        if (marks.Any(m => m.Edge.IsSame(key) && m.Fraction == fraction))
            return table;
        return new TagTable(table.Root, table.Placed, table.Lost.Remove(tag), table.UntaggedWhy, table.Marks.SetItem(tag, marks.Add(new Mark(key, fraction, atRoot))));
    }

    /// <summary>
    /// The table with <paramref name="tag"/> on <paramref name="subs"/> as well, sub-shapes of an object holding
    /// <paramref name="here"/>: rooted there if this table doesn't answer for it (a new table, then).
    /// </summary>
    internal TagTable With(Shape here, string tag, IEnumerable<Shape> subs)
    {
        var table = AnswersFor(here) ? this : new TagTable(here, Empty.Placed, Empty.Lost);
        var keys = table.Placed.TryGetValue(tag, out var had) ? had : [];
        var added = keys.ToBuilder();
        foreach (var sub in subs)
        {
            var key = table.KeyOf(here, sub);
            if (!added.Any(k => k.IsSame(key)))
                added.Add(key);
        }
        return new TagTable(table.Root, table.Placed.SetItem(tag, added.ToImmutable()), table.Lost.Remove(tag), null, table.Marks);
    }

    /// <summary>The table without <paramref name="tag"/>, on anything or lost.</summary>
    internal TagTable Without(string tag) => new(Root, Placed.Remove(tag), Lost.Remove(tag), null, Marks.Remove(tag));

    /// <summary>The table with <paramref name="tag"/> noted as lost, for <paramref name="why"/>, where it is on nothing.</summary>
    internal TagTable WithLost(string tag, string why) =>
        Placed.ContainsKey(tag) || Marks.ContainsKey(tag) || Lost.ContainsKey(tag) ? this : new TagTable(Root, Placed, Lost.SetItem(tag, why), null, Marks);

    /// <summary>
    /// The same tags, rooted at <paramref name="root"/>, a shape holding the very sub-shapes the table answers for in
    /// <paramref name="here"/> (the object wrapped in a compound, or unwrapped from one).
    /// </summary>
    internal TagTable Rerooted(Shape here, Shape root)
    {
        // Keyed as the sub-shapes are now, which is as they are in the new root, the object's shape from now on
        var placed = Placed.ToBuilder();
        foreach (var (tag, keys) in Placed)
            placed[tag] = [.. keys.Select(k => HereOf(here, k))];
        var marks = Marks.ToBuilder();
        foreach (var (tag, list) in Marks)
            marks[tag] = [.. list.Select(m => HereOf(here, m))];
        return new TagTable(root, placed.ToImmutable(), Lost, UntaggedWhy, marks.ToImmutable());
    }

    /// <summary>
    /// The same tags on a copy of <paramref name="here"/> with its geometry moved by <paramref name="moved"/>, rooted at
    /// <paramref name="copy"/>, which has the same vertices, edges and faces one for one (<paramref name="images"/>): a mirror
    /// placed (decision 82904). A sub-shape without an image keeps its tag as lost.
    /// </summary>
    internal TagTable Copied(Shape here, IReadOnlyDictionary<Shape, Shape> images, Shape copy, in Transform3D moved)
    {
        var table = new TagTable(copy, Empty.Placed, Lost, UntaggedWhy);
        foreach (var (tag, keys) in Placed)
            foreach (var key in keys)
                table = images.TryGetValue(HereOf(here, key), out var image) ? table.With(copy, tag, [image]) : table.WithLost(tag, "the mirrored copy doesn't hold what it was on");
        foreach (var (tag, marks) in Marks)
            foreach (var key in marks)
            {
                var mark = HereOf(here, key);
                table = images.TryGetValue(mark.Edge, out var image) ? table.WithMark(copy, tag, image, mark.Fraction, mark.Point.Transformed(moved))
                    : table.WithLost(tag, "the mirrored copy doesn't hold what it was on");
            }
        return table;
    }

    /// <summary>
    /// The tags of the objects an operation was given, carried to what it made by its own record of what became of their
    /// sub-shapes (<paramref name="images"/>: each given vertex or edge to the vertices or edges of the result it became, none
    /// where it is in none), rooted at <paramref name="result"/>. A tag all of whose sub-shapes went is lost, for
    /// <paramref name="lostWhy"/>. This one step is how a tag would be carried through any operation's record, so carrying
    /// tags through history later is this, step by step (decision 3404).
    /// </summary>
    internal static TagTable Through(IEnumerable<(Shape Here, TagTable Table)> sources, Func<Shape, IReadOnlyList<Shape>> images, Shape result,
                                     Func<string, IReadOnlyList<Shape>, string> lostWhy, out List<(string Tag, List<Shape> Gone)> lost)
    {
        var table = new TagTable(result, Empty.Placed, Empty.Lost);
        var gone = new SortedDictionary<string, List<Shape>>(StringComparer.Ordinal);
        var lostBefore = new SortedDictionary<string, string>(StringComparer.Ordinal);
        foreach (var (here, source) in sources)
        {
            foreach (var (tag, keys) in source.Placed)
                foreach (var key in keys)
                {
                    var sub = source.HereOf(here, key);
                    var made = images(sub);
                    if (made.Count > 0)
                        table = table.With(result, tag, made);
                    else if (gone.TryGetValue(tag, out var list))
                        list.Add(sub);
                    else
                        gone[tag] = [sub];
                }
            // A mark goes to the piece of its edge's images that holds its point, its fraction measured again there
            foreach (var (tag, marks) in source.Marks)
                foreach (var key in marks)
                {
                    var mark = source.HereOf(here, key);
                    Shape? piece = null;
                    double nearest = double.MaxValue;
                    foreach (var made in images(mark.Edge))
                    {
                        if (made.Type != ShapeKind.Edge)
                            continue;
                        double d = made.DistanceTo(mark.Point);
                        if (d <= Math.Max(Constants.Tolerance, ((Edge)made).Tolerance) && d < nearest)
                            (piece, nearest) = (made, d);
                    }
                    if (piece is { } on)
                        table = table.WithMark(result, tag, on, ReferencePoints.Walk.EdgeFraction((Edge)on, mark.Point), mark.Point);
                    else if (gone.TryGetValue(tag, out var list))
                        list.Add(mark.Edge);
                    else
                        gone[tag] = [mark.Edge];
                }
            foreach (var (tag, why) in source.Lost)
                lostBefore.TryAdd(tag, why);
        }
        lost = [.. gone.Select(g => (g.Key, g.Value))];
        // A tag on nothing of the result: lost here, or lost before and said why then
        foreach (var (tag, subs) in gone)
            table = table.WithLost(tag, lostWhy(tag, subs));
        foreach (var (tag, why) in lostBefore)
            table = table.WithLost(tag, why);
        return table;
    }

    // ---- the text of a tag ----

    /// <summary>The most characters a tag has.</summary>
    internal const int MaxLength = 32;

    /// <summary>
    /// Checks a tag's text: 1 to 32 letters (ASCII), digits, '-' and '_', starting with a letter (decision 3400). Case
    /// counts, and there is no '.', so a tag is never mistaken for a sketch's point path.
    /// </summary>
    /// <exception cref="ArgumentNullException">The tag is null.</exception>
    /// <exception cref="ArgumentException">The tag breaks the rule.</exception>
    internal static string Checked(string tag, string paramName)
    {
        LayerArgumentNullException.ThrowIfNull(tag, paramName);
        if (tag.Length is 0 or > MaxLength)
            throw new LayerArgumentException($"A tag is 1 to {MaxLength} characters long, not {tag.Length}: \"{tag}\".", paramName);
        if (!char.IsAsciiLetter(tag[0]))
            throw new LayerArgumentException($"A tag starts with a letter: \"{tag}\".", paramName);
        foreach (char c in tag)
            if (!(char.IsAsciiLetterOrDigit(c) || c is '-' or '_'))
                throw new LayerArgumentException($"A tag holds only letters, digits, '-' and '_': \"{tag}\" holds '{c}'.", paramName);
        return tag;
    }
}
