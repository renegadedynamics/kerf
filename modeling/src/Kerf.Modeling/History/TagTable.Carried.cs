using System.Collections.Immutable;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>How far an operation's record can be believed about what became of a tagged sub-shape (decision 77002).</summary>
[Flags]
internal enum TagTrust
{
    /// <summary>What it says became of a sub-shape is so; what it calls removed is looked for where it lay, and lost if nothing is there.</summary>
    Sure = 0,

    /// <summary>The operation moves what it is given (a draft, an offset): one the record calls removed can't be looked for, so its fate isn't told.</summary>
    Moves = 1,

    /// <summary>
    /// The record is wrong about some edges and vertices (a shell, an offset of faces, until lane HIS's 74003): of these, only one
    /// that is itself in the result is told, where no other lies on it.
    /// </summary>
    FacesOnly = 2,

    /// <summary>
    /// The operation keeps this record from the object's history, as it leaves some sub-shapes out: what it tells of is
    /// carried, and a tag of which any piece is left out isn't told.
    /// </summary>
    Partial = 4,

    /// <summary>
    /// The record ties some vertices to another's (a sheet thickened both ways): they are told as those of
    /// <see cref="FacesOnly"/> are.
    /// </summary>
    NotVertices = 8,

    /// <summary>
    /// A solid's fillet or chamfer: its record may give every face along a run of edges to the first of them, so where one
    /// edge made faces and one beside it that is gone made none, neither's are told. And it may leave out a piece of an
    /// edge it cut, so the pieces are looked for as a partial record's are (until lane HIS's 74001).
    /// </summary>
    Runs = 16,

    /// <summary>The record is wrong about some of every kind (a solid's offset, until lane HIS's 74003): nothing is told.</summary>
    Nothing = 32,

    /// <summary>
    /// The operation puts a sub-shape somewhere else (a draft, an offset, a shell's rim, an extrusion or thickening both ways):
    /// where one is gone, what the record says was generated from it of its own kind is that sub-shape as it is now. Of any
    /// other operation it isn't: a loft's side edges are generated from the edges of the sections they cross.
    /// </summary>
    Replaces = 64,
}

internal sealed partial class TagTable
{
    /// <summary>
    /// What a step did to a tag that its caller is to be warned of, once, as the outermost step ends: the tag, the step, whether
    /// it is lost or can't be told, and the sub-shapes given that had it.
    /// </summary>
    internal sealed record Note(string Tag, string Step, bool IsLost, ImmutableArray<Shape> On);

    /// <summary>An object an operation was given: its shape there, its tags, and whether their loss is the caller's to hear of
    /// (the part cut, and not the tool; the owner's ruling, 24 December 2026).</summary>
    internal readonly record struct Source(Shape Here, TagTable Table, bool Main);

    /// <summary>
    /// Which table this is, held by those made from it while a step runs (<see cref="From"/>): apart from the table, so it
    /// keeps no shape.
    /// </summary>
    private readonly object _token = new();

    /// <summary>The tables whose tags this one answers for, by their tokens; none once the outermost step has ended.</summary>
    private ImmutableArray<object> From { get; }

    /// <summary>What the caller is yet to be warned of; none once the outermost step has ended.</summary>
    internal ImmutableArray<Note> Notes { get; }

    /// <summary>Whether every tag of <paramref name="table"/> was looked at in making this one.</summary>
    internal bool Heard(TagTable table) => ReferenceEquals(this, table) || From.Contains(table._token);

    /// <summary>Whether <paramref name="table"/> is of something a step still running made (a piece it measured, a tool it cut)
    /// of objects whose tags this one answers for: they are told already.</summary>
    internal bool HeardAllOf(TagTable table) => !table.From.IsEmpty && table.From.All(t => ReferenceEquals(t, _token) || From.Contains(t));

    private static ImmutableArray<object> HeardOf(IEnumerable<TagTable> tables)
    {
        var tokens = ImmutableArray.CreateBuilder<object>();
        foreach (var table in tables)
            foreach (var token in table.From.Add(table._token))
                if (!tokens.Contains(token))
                    tokens.Add(token);
        return tokens.ToImmutable();
    }

    /// <summary>This table once its caller has been warned: without what only the steps running needed.</summary>
    internal TagTable Settled() => From.IsEmpty && Notes.IsEmpty ? this : Changed(from: [], notes: []);

    /// <summary>
    /// The table with every tag of <paramref name="other"/>, a table it hasn't heard, as not told by
    /// <paramref name="step"/>: the step took the object in and recorded nothing of it.
    /// </summary>
    internal TagTable WithUntold(TagTable other, string step, bool main)
    {
        var table = this;
        var notes = Notes.Concat(other.Notes).ToList();
        foreach (var (tag, why) in other.Lost)
            table = table.WithLost(tag, why);
        foreach (var (tag, why) in other.Unknown)
            table = table.WithUnknown(tag, why);
        foreach (var tag in other.Placed.Keys.Concat(other.Marks.Keys).Distinct(StringComparer.Ordinal))
        {
            if (other.Unknown.ContainsKey(tag))
                continue;
            var on = other.On(tag);
            table = table.WithUnknown(tag, UntoldWhy(step, on));
            if (main)
                notes.Add(new Note(tag, step, false, on));
        }
        return table.Changed(from: HeardOf([table, other]), notes: [.. notes]);
    }

    /// <summary>An empty table on <paramref name="root"/>, to add what couldn't be told to.</summary>
    internal static TagTable On(Shape root) => new(root, Empty.Placed, NoWhys);

    // What has a tag, each sub-shape and the edge of each mark
    private ImmutableArray<Shape> On(string tag) =>
        [.. Placed.TryGetValue(tag, out var keys) ? keys : [], .. (Marks.TryGetValue(tag, out var marks) ? marks : []).Select(m => m.Edge)];

    /// <summary>
    /// The tags of the objects an operation was given, carried to what it made by its record (decision 77001; the kernel's,
    /// never by position). For each sub-shape with a tag:
    /// <list type="number">
    /// <item>what it is in the result has the tag: itself, every piece it was rebuilt into, one of its own kind made from it
    /// where it is gone (an offset face), and what was made from it of a higher kind (an extrusion's side, from its
    /// profile's edge). A tag never goes to a lower kind: a cut face's new edges haven't its tag;</item>
    /// <item>where the record says nothing of it, or there is none, the tag is unknown;</item>
    /// <item>where the record calls it removed, the result is looked at: if anything of its kind lies on it, the record is
    /// doubted and the tag unknown, else the tag is lost, unless something else in the result has it.</item>
    /// </list>
    /// </summary>
    /// <param name="sources">The tagged objects given, first the one the operation works on.</param>
    /// <param name="result">What the operation made.</param>
    /// <param name="record">Its record, or null where it has none. Nothing made at all needs none: every tag is lost.</param>
    /// <param name="step">The operation, as the history names it ("Cut").</param>
    /// <param name="trust">How far the record is believed.</param>
    /// <param name="moved">Where a transformed copy puts a point, for the points along edges; null where nothing is moved.</param>
    /// <param name="cut">What a cut was made in, tagged or not: a tag of the tools goes to nothing it already had (decision
    /// 77007). Null for any other operation.</param>
    internal static TagTable Carried(IReadOnlyList<Source> sources, Shape result, ModelHistory? record, string step, TagTrust trust, Transform3D? moved = null,
                                     IReadOnlyList<Shape>? cut = null)
    {
        var there = new Remains(result);
        var placed = new SortedDictionary<string, (HashSet<Shape> Had, ImmutableArray<Shape>.Builder On)>(StringComparer.Ordinal);
        var marks = new SortedDictionary<string, List<Mark>>(StringComparer.Ordinal);
        var lost = new SortedDictionary<string, string>(StringComparer.Ordinal);
        var unknown = new SortedDictionary<string, string>(StringComparer.Ordinal);
        var notes = ImmutableArray.CreateBuilder<Note>();
        // What became of each sub-shape, asked once however many tags it has
        var fates = new Dictionary<Shape, (List<Shape> Images, bool Told)>(ShapeComparer.Same);
        HashSet<Shape>? runs = null;
        // Whether a tag may be called lost on the record's word
        bool believed = (trust & ~(TagTrust.Runs | TagTrust.Replaces)) is TagTrust.Sure;
        var had = new Dictionary<ShapeKind, HashSet<Shape>>();
        foreach (var (here, source, main) in sources)
        {
            notes.AddRange(source.Notes);
            foreach (var (tag, why) in source.Lost)
                lost.TryAdd(tag, why);
            foreach (var (tag, why) in source.Unknown)
                unknown.TryAdd(tag, why);
            // A table the object no longer answers from: its shape was made anew without a record
            bool stale = !source.AnswersFor(here);
            foreach (var tag in source.Placed.Keys.Union(source.Marks.Keys, StringComparer.Ordinal))
            {
                bool any = false;
                var gone = new List<Shape>();
                var untold = new List<Shape>();
                var theirs = new List<Shape>();
                foreach (var key in source.Placed.TryGetValue(tag, out var keys) ? keys : [])
                {
                    var sub = stale ? key : source.HereOf(here, key);
                    var (images, told) = stale ? ([], false) : Fate(sub);
                    if (!main && AllHad(ref images) && told)
                    {
                        theirs.Add(sub);
                        continue;
                    }
                    if (images.Count > 0)
                    {
                        any = true;
                        if (!placed.TryGetValue(tag, out var on))
                            placed[tag] = on = (new(ShapeComparer.Same), ImmutableArray.CreateBuilder<Shape>());
                        foreach (var image in images)
                            if (on.Had.Add(image))
                                on.On.Add(image);
                    }
                    if (!told)
                        untold.Add(sub);
                    else if (images.Count == 0)
                        gone.Add(sub);
                }
                foreach (var key in source.Marks.TryGetValue(tag, out var points) ? points : [])
                {
                    var mark = stale ? key : source.HereOf(here, key);
                    var (images, told) = stale ? ([], false) : Fate(mark.Edge);
                    if (!main && AllHad(ref images) && told)
                    {
                        theirs.Add(mark.Edge);
                        continue;
                    }
                    if (Holding(mark, images) is { } held)
                    {
                        any = true;
                        if (!marks.TryGetValue(tag, out var on))
                            marks[tag] = on = [];
                        if (!on.Any(m => m.Edge.IsSame(held.Edge) && m.Fraction == held.Fraction))
                            on.Add(held);
                    }
                    else if (!told || !believed || there.Any(ShapeKind.Edge, e => Remains.IsOn(e, mark.Point)))
                        untold.Add(mark.Edge);
                    else
                        gone.Add(mark.Edge);
                }
                if (untold.Count > 0)
                {
                    unknown.TryAdd(tag, UntoldWhy(step, [.. untold]));
                    if (main)
                        notes.Add(new Note(tag, step, false, [.. untold]));
                }
                else if (!any && gone.Count > 0)
                {
                    lost.TryAdd(tag, LostWhy(step, [.. gone]));
                    if (main)
                        notes.Add(new Note(tag, step, true, [.. gone]));
                }
                else if (!any && theirs.Count > 0)
                    lost.TryAdd(tag, $"{Of(step)} made nothing with {What([.. theirs])} it was on: what lies there was there before");
            }
        }
        // On something of the result, a tag isn't lost, though what one object gave had it is; one partly unknown says so
        return new TagTable(result,
            placed.ToImmutableSortedDictionary(p => p.Key, p => p.Value.On.ToImmutable(), StringComparer.Ordinal),
            lost.Where(l => !placed.ContainsKey(l.Key) && !marks.ContainsKey(l.Key) && !unknown.ContainsKey(l.Key)).ToImmutableSortedDictionary(StringComparer.Ordinal),
            null, marks.ToImmutableSortedDictionary(m => m.Key, m => m.Value.ToImmutableArray(), StringComparer.Ordinal),
            unknown.ToImmutableSortedDictionary(StringComparer.Ordinal), HeardOf(sources.Select(s => s.Table)), notes.ToImmutable());

        // Of a tool's, leaves only what the tool made; whether there was something and none of it is
        bool AllHad(ref List<Shape> images)
        {
            if (cut is null || images.Count == 0)
                return false;
            images = [.. images.Where(i => !Had(i))];
            return images.Count == 0;
        }

        // Whether what a cut was made in already had a sub-shape of the result, whole or not
        bool Had(Shape image)
        {
            if (!had.TryGetValue(image.Type, out var all))
            {
                had[image.Type] = all = new(ShapeComparer.Same);
                foreach (var sub in cut!.SelectMany(c => TopoUtil.Unique(c, image.Type)))
                {
                    all.Add(sub);
                    all.UnionWith(record!.Modified(sub));
                }
            }
            return all.Contains(image);
        }

        (List<Shape> Images, bool Told) Fate(Shape sub)
        {
            if (!fates.TryGetValue(sub, out var fate))
                fates[sub] = fate = FateOf(sub);
            return fate;
        }

        (List<Shape> Images, bool Told) FateOf(Shape sub)
        {
            // Everything was cut away: gone, whatever is recorded
            if (there.IsNothing)
                return ([], true);
            if (record is null || trust.HasFlag(TagTrust.Nothing))
                return ([], false);
            if (trust.HasFlag(TagTrust.FacesOnly) && sub.Type != ShapeKind.Face || trust.HasFlag(TagTrust.NotVertices) && sub.Type == ShapeKind.Vertex)
                return there.Holds(sub) ? ([sub], !there.AnyOn(sub, [sub])) : ([], false);
            var images = new List<Shape>();
            void Add(Shape image)
            {
                if (!images.Any(i => i.IsSame(image)))
                    images.Add(image);
            }
            bool told = true;
            foreach (var piece in record.Modified(sub))
                if (there.Holds(piece))
                    Add(piece);
                else
                    // Rebuilt into what isn't there: the record is out of step with the result, so there may be more of it
                    told = false;
            if (there.Holds(sub))
                Add(sub);
            // Gone, by the record: not if anything of its kind lies where it was, and then nothing made from it stands for it
            bool gone = images.Count == 0;
            if ((gone || trust.HasFlag(TagTrust.Partial) || trust.HasFlag(TagTrust.Runs) && sub.Type != ShapeKind.Face && !there.Holds(sub))
                && there.AnyOn(sub, images))
                told = false;
            if (gone && sub.Type == ShapeKind.Edge && trust.HasFlag(TagTrust.Runs) && (runs ??= Mixed(sources.Select(s => s.Here), record, there)).Contains(sub))
                return ([], false);
            var made = record.Generated(sub).Where(there.Holds).ToList();
            if (gone && told && trust.HasFlag(TagTrust.Replaces))
                foreach (var one in made.Where(m => m.Type == sub.Type))
                    Add(one);
            foreach (var one in made.Where(m => m.Type != ShapeKind.Solid && Rank(m) > Rank(sub)))
                Add(one);
            // With nothing of it at all, that it is gone is believed only of a record sure of it, that says so
            return (images, told && (images.Count > 0 || believed && record.IsRemoved(sub)));
        }

        // The mark on the piece of its edge that holds its point, its fraction measured again there; on a copy, at its fraction
        Mark? Holding(Mark mark, List<Shape> images)
        {
            try
            {
                return Held(mark, [.. images.Where(i => i.Type == ShapeKind.Edge)]);
            }
            catch (ResultFailureException)
            {
                // Couldn't be measured: not found
                return null;
            }
        }

        Mark? Held(Mark mark, List<Shape> edges)
        {
            if (moved is { } to)
                return edges.Select(e => MarkOn(e, mark.Fraction, mark.Point.Transformed(to))).FirstOrDefault(m => m is not null);
            Shape? on = null;
            double nearest = double.MaxValue;
            foreach (var edge in edges)
                if (Remains.Away(edge, mark.Point) is { } d && d <= Remains.Within(edge) && d < nearest)
                    (on, nearest) = (edge, d);
            return on is { } piece ? new Mark(piece, ReferencePoints.Walk.EdgeFraction((Edge)piece, mark.Point), mark.Point) : null;
        }
    }

    // The point a copied edge's mark goes to: at its fraction, from the end its direction in the copy starts at; null where
    // it is on neither
    private static Mark? MarkOn(Shape image, double fraction, Point3D point)
    {
        foreach (double at in (ReadOnlySpan<double>)[fraction, 1 - fraction])
            if (ReferencePoints.Walk.PointOf((Edge)image, at).DistanceTo(point) <= Math.Max(1e-6, 10 * Remains.Within(image)))
                return new Mark(image, at, point);
        return null;
    }

    /// <summary>
    /// The edges of an input whose rounds the record may have mixed up: each that is gone and made faces, with those joined to
    /// it, through one another, that are gone and made none. Told by what touches what, not by where the faces lie.
    /// </summary>
    private static HashSet<Shape> Mixed(IEnumerable<Shape> inputs, ModelHistory record, Remains there)
    {
        var mixed = new HashSet<Shape>(ShapeComparer.Same);
        var rounded = new List<Shape>();
        var none = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        foreach (var edge in inputs.SelectMany(i => TopoUtil.Unique(i, ShapeKind.Edge)))
        {
            if (((Edge)edge).IsDegenerate || there.Holds(edge) || record.Modified(edge).Any(there.Holds))
                continue;
            int faces = record.Generated(edge).Count(g => g.Type == ShapeKind.Face && there.Holds(g));
            if (faces > 0)
                rounded.Add(edge);
            else
                foreach (var end in TopoUtil.Unique(edge, ShapeKind.Vertex))
                    (none.TryGetValue(end, out var at) ? at : none[end] = []).Add(edge);
        }
        if (rounded.Count == 0 || none.Count == 0)
            return mixed;
        var reach = new Stack<Shape>();
        foreach (var edge in rounded)
        {
            reach.Push(edge);
            while (reach.TryPop(out var from))
                foreach (var end in TopoUtil.Unique(from, ShapeKind.Vertex))
                    foreach (var beside in none.TryGetValue(end, out var at) ? at : [])
                        if (mixed.Add(beside))
                        {
                            mixed.Add(edge);
                            reach.Push(beside);
                        }
        }
        return mixed;
    }

    private static int Rank(Shape shape) => shape.Type switch { ShapeKind.Vertex => 0, ShapeKind.Edge => 1, ShapeKind.Face => 2, _ => 3 };

    // ---- the words ----

    private static string LostWhy(string step, ImmutableArray<Shape> on) => $"{Of(step)} left nothing of {What(on)} it was on";

    private static string UntoldWhy(string step, ImmutableArray<Shape> on) => $"{Of(step)} doesn't say for certain what became of {What(on)} it was on";

    /// <summary>
    /// The warnings of what the caller hasn't heard yet, one for each step and fate: the tags are its ids, the sub-shapes
    /// given that had them its shapes.
    /// </summary>
    internal IEnumerable<Diagnostic> Warnings()
    {
        foreach (var group in Notes.GroupBy(n => (n.Step, n.IsLost)))
        {
            var tags = group.Select(n => n.Tag).Distinct(StringComparer.Ordinal).ToList();
            var on = group.SelectMany(n => n.On).Distinct(ShapeComparer.Same).ToImmutableArray();
            string tagged = $"{What(on)} tagged {Quoted(tags)}";
            yield return Diagnostic.Warning(group.Key.IsLost ? ModelingDiagnostics.TagLost : ModelingDiagnostics.TagUnknown,
                    group.Key.IsLost ? $"{Of(group.Key.Step)} left nothing of {tagged}."
                    : $"{Of(group.Key.Step)} doesn't say for certain what became of {tagged}, so {(tags.Count == 1 ? "it" : "they")} can't be found on the result. "
                      + "Tag it again on what was made, to find it there.")
                .WithIds(tags).WithShapes(on);
        }
    }

    // At most ten in the words: the ids have them all
    private static string Quoted(List<string> tags)
    {
        const int most = 10;
        var said = tags.Take(tags.Count > most ? most - 1 : most).Select(t => $"\"{t}\"").ToList();
        if (tags.Count > most)
            said.Add($"{(tags.Count - most + 1).ToString(CultureInfo.InvariantCulture)} others");
        return said.Count == 1 ? said[0] : $"{string.Join(", ", said.SkipLast(1))} and {said[^1]}";
    }

    // "the face", "the 3 edges", "what" where they are of several kinds
    private static string What(ImmutableArray<Shape> on)
    {
        if (on.IsEmpty || on.Any(s => s.Type != on[0].Type))
            return "what";
        string count = on.Length == 1 ? "" : on.Length.ToString(CultureInfo.InvariantCulture) + " ";
        return "the " + count + (on[0].Type, on.Length == 1) switch
        {
            (ShapeKind.Vertex, true) => "vertex",
            (ShapeKind.Vertex, _) => "vertices",
            (ShapeKind.Edge, true) => "edge",
            (ShapeKind.Edge, _) => "edges",
            (_, true) => "face",
            _ => "faces",
        };
    }

    // The operation in words, from its name in the history
    private static string Of(string step) => step switch
    {
        "" => "The operation that made it",
        "Intersect" => "The intersection",
        "Extrude" => "The extrusion",
        "Revolve" => "The revolution",
        "Thicken" => "The thickening",
        "OffsetFaces" => "The offset of its faces",
        "Sew" => "The sewing",
        "Enclose" => "The enclosing",
        "Clean" => "The clean-up",
        _ => $"The {step.ToLowerInvariant()}",
    };

    /// <summary>
    /// What an operation left, asked where a tagged sub-shape was that its record calls removed: only then, so its boxes and
    /// points are worked out as they are first needed. It never says what has a tag, only that the record is to be doubted.
    /// </summary>
    private sealed class Remains
    {
        private const double Tolerance = 1e-5;
        private readonly Dictionary<ShapeKind, HashSet<Shape>> _held = [];
        // Each measured once, however many are gone
        private readonly Dictionary<ShapeKind, (Shape Shape, BoundingBox Box)[]> _boxes = [];

        private readonly Shape _result;

        internal Remains(Shape result)
        {
            _result = result;
            IsNothing = TopoUtil.IsNothing(result);
        }

        internal bool IsNothing { get; }

        private HashSet<Shape> Of(ShapeKind kind)
        {
            if (!_held.TryGetValue(kind, out var held))
                _held[kind] = held = new(TopoUtil.Unique(_result, kind), ShapeComparer.Same);
            return held;
        }

        internal bool Holds(Shape shape) => shape.Type is ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face && Of(shape.Type).Contains(shape);

        internal bool Any(ShapeKind kind, Func<Shape, bool> test) => Of(kind).Any(test);

        /// <summary>Whether anything of a sub-shape's kind but <paramref name="images"/> lies on it (<see cref="LieTogether"/>).</summary>
        internal bool AnyOn(Shape gone, List<Shape> images)
        {
            if (!_boxes.TryGetValue(gone.Type, out var all))
                _boxes[gone.Type] = all = [.. Of(gone.Type).Select(s => (s, BoxOf(s)))];
            var box = BoxOf(gone) is { IsEmpty: false } known ? known.Enlarged(Tolerance) : default;
            try
            {
                foreach (var (piece, at) in all)
                    if ((box.IsEmpty || at.IsEmpty || !box.Disjoint(at)) && !images.Any(i => i.IsSame(piece)) && LieTogether(piece, at, gone, box))
                        return true;
                return false;
            }
            catch (ResultFailureException)
            {
                // It couldn't be looked at: doubted, and the operation stands
                return true;
            }
        }

        internal static double Within(Shape edge) => Math.Max(Constants.Tolerance, ((Edge)edge).Tolerance);

        internal static bool IsOn(Shape edge, Point3D point) => !((Edge)edge).IsDegenerate && !(Away(edge, point) > Within(edge));

        /// <summary>
        /// Whether two sub-shapes of a kind share more than their borders: two vertices in one place; two edges with two of
        /// five points inside one on the other; two faces with a fifth of up to fourteen points inside one on the other, not
        /// all in a line, as those of a plane on a cylinder's side are. Either may be a piece of the other.
        /// </summary>
        private static bool LieTogether(Shape left, BoundingBox leftBox, Shape gone, BoundingBox goneBox)
        {
            if (left.Type == ShapeKind.Vertex)
                return ((Vertex)left).Point.DistanceTo(((Vertex)gone).Point) <= Math.Max(Tolerance, ((Vertex)left).Tolerance);
            if (left.Type == ShapeKind.Edge && (((Edge)left).IsDegenerate || ((Edge)gone).IsDegenerate))
                return false;
            return Lies(left, gone, goneBox) || Lies(gone, left, leftBox);
        }

        /// <summary>How far a point is from a shape, by the kernel's measure, so that one it can't prove the least is no warning of
        /// the operation's; null where it fails, which is taken for being there: doubted.</summary>
        internal static double? Away(Shape shape, Point3D point) =>
            Kerf.Measurement.MeasureOperations.Distance(shape, Kerf.Construction.ShapeFactory.VertexAt(point)).TryGetValue(out var d) ? d.Value : null;

        // A vertex's is its point, enlarged by its tolerance; empty where the box can't be had, which is taken for anywhere
        private static BoundingBox BoxOf(Shape shape) => shape.Type == ShapeKind.Vertex
            ? new BoundingBox(((Vertex)shape).Point, ((Vertex)shape).Point).Enlarged(((Vertex)shape).Tolerance)
            : Kerf.Measurement.MeasureOperations.Bounds(shape, optimal: false).TryGetValue(out var box) ? box : default;

        // The box is of what the points are measured to, or empty where it isn't known: a point outside it needn't be measured
        private static bool Lies(Shape piece, Shape on, BoundingBox box)
        {
            bool Near(Point3D p, double reach) => (box.IsEmpty || box.Enlarged(reach).Contains(p)) && !(Away(on, p) > reach);
            double within = Tolerance;
            if (piece.Type == ShapeKind.Edge)
            {
                within = Math.Max(within, Math.Max(((Edge)piece).Tolerance, ((Edge)on).Tolerance));
                return ((ReadOnlySpan<double>)[0.13, 0.31, 0.5, 0.71, 0.89]).ToArray().Count(t => Near(ReferencePoints.Walk.PointOf((Edge)piece, t), within)) >= 2;
            }
            var points = Inside((Face)piece);
            // Too thin to find a point in: not known, so doubted
            if (points.Count == 0)
                return true;
            var hit = points.Where(p => Near(p, within)).ToList();
            if (hit.Count < Math.Max(1, (points.Count + 4) / 5))
                return false;
            if (hit.Count < 3)
                return true;
            var a = hit[0];
            var b = hit.MaxBy(p => p.DistanceTo(a));
            var along = b - a;
            return hit.Any(p => (p - a).Cross(along).Magnitude > 1e-3 * along.Magnitude);
        }

        // Up to fourteen points inside a face, spread over it; one that can't be told from outside is left out
        private static List<Point3D> Inside(Face face)
        {
            var points = new List<Point3D>();
            foreach (int n in (ReadOnlySpan<int>)[7, 23])
            {
                for (int q = 0; q < n * n && points.Count < 14; q++)
                {
                    int cell = q * 19 % (n * n);
                    var p = TopoUtil.FacePosition(face, (cell / n + 0.47) / n, (cell % n + 0.53) / n);
                    if (face.IsOnFace(p, Constants.Tolerance).TryGetValue(out bool on) && on)
                        points.Add(p);
                }
                if (points.Count >= 4)
                    break;
            }
            return points;
        }
    }
}
