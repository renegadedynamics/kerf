using System.Diagnostics.Contracts;
using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// The record of what an operation did to its inputs' sub-shapes.
/// </summary>
/// <remarks>
/// <para>
/// What became of each tracked sub-shape of an input is one or more of these: untouched (still there,
/// unchanged), modified (rebuilt into one or more sub-shapes of the same kind), generating (a sub-shape of
/// another kind was made from it, as a face is made from an edge by an extrusion) or removed. One can be both generating
/// and removed: a filleted edge, or a face offset to a new place. Where an operation can't tell what became of a
/// sub-shape, its state is unknown: it isn't in the result, <see cref="IsRemoved"/> is false, and
/// <see cref="Modified"/> and <see cref="Generated"/> give nothing. That isn't a removal. Booleans and
/// <c>ShapeUpgrade_UnifySameDomain</c> hand over a complete record (the kernel's operations return it with their result);
/// other algorithms answer per sub-shape and the modelling layer collects those answers.
/// </para>
/// <para>
/// Records chain with <see cref="Merge"/>, so that after a fuse and a clean a face of the original input
/// still maps to the face it became. A record also knows which inputs were already there (<see cref="ExistingInputs"/>)
/// and which the operation brought in (<see cref="AddedInputs"/>): for <c>a + b</c> the argument and the tool.
/// That is what lets a sub-shape of the result be classified as last or new.
/// </para>
/// <para>
/// Unlike build123d's, a record is immutable: <see cref="Merge"/> returns a new record, so the shapes that
/// share one can't see it change.
/// </para>
/// </remarks>
public sealed class ModelHistory
{
    // The kernel's record, immutable
    private readonly ShapeHistory _wrapped;
    // Both traces, worked out when first asked for and then shared. One object, published by one reference write, as a
    // record is read from many threads at once: a nullable pair, as this was, is written a field at a time, and a thread
    // reading while another wrote it saw it set with its traces still null (Swarf's report of 4 December 2026)
    private Traced? _traces;
    // Whether the operation takes away what it makes others from (a fillet, a chamfer, an offset, a draft): a chain then keeps
    // both, that it is gone and what it made. The kernel's own chain keeps one of the two, as OCCT's, and a Boolean's record is
    // chained so (kernel decision 74001)
    private readonly bool _keepsMakers;

    private sealed record Traced(ShapeTrace Before, ShapeTrace Brought);

    /// <summary>The sub-shape types BRepTools_History records; wires, shells and compounds are containers.</summary>
    internal static readonly ShapeKind[] TrackedTypes =
    [
        ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid,
    ];

    /// <summary>The inputs that were already there.</summary>
    public IReadOnlyList<Shape> ExistingInputs { get; }

    /// <summary>The inputs the operation brought in.</summary>
    public IReadOnlyList<Shape> AddedInputs { get; }

    private ModelHistory(ShapeHistory history, IEnumerable<Shape> existingInputs,
                         IEnumerable<Shape> addedInputs, bool keepsMakers = false)
    {
        _wrapped = history;
        _keepsMakers = keepsMakers;
        ExistingInputs = existingInputs.ToArray();
        AddedInputs = addedInputs.ToArray();
    }

    /// <summary>An empty record: everything came through untouched.</summary>
    public ModelHistory(IEnumerable<Shape>? existingInputs = null, IEnumerable<Shape>? addedInputs = null)
        : this(ShapeHistory.Empty, existingInputs ?? [], addedInputs ?? []) { }

    /// <summary>A record of the kernel's history of an operation (immutable, so shared).</summary>
    public static ModelHistory FromHistory(ShapeHistory? history, IEnumerable<Shape>? existingInputs = null,
                                           IEnumerable<Shape>? addedInputs = null) =>
        new(history ?? ShapeHistory.Empty, existingInputs ?? [], addedInputs ?? []);

    /// <summary>This record with every shape it names moved by <paramref name="by"/>: that of an operation that ran on its inputs
    /// moved, where they are.</summary>
    internal ModelHistory Moved(Placement by)
    {
        // Removals first: a relation said after it doesn't take one back, and one said before it is lost
        var entries = _wrapped.Entries.Select(e => new ShapeHistoryEntry(Relocation.Of(e.Initial, by), e.Kind, [.. e.Results.Select(r => Relocation.Of(r, by))])).ToList();
        ShapeHistoryEntry[] ordered = [.. entries.Where(e => e.Kind == ShapeHistoryKind.Removed), .. entries.Where(e => e.Kind != ShapeHistoryKind.Removed)];
        return new(ShapeHistory.Create(ordered), ExistingInputs.Select(s => Relocation.Of(s, by)), AddedInputs.Select(s => Relocation.Of(s, by)), _keepsMakers);
    }

    /// <summary>This record, of an operation that takes away what it makes others from: see <c>_keepsMakers</c>.</summary>
    internal ModelHistory KeepingMakers() => _keepsMakers ? this : new(_wrapped, ExistingInputs, AddedInputs, keepsMakers: true);

    /// <summary>The kernel's history this record holds.</summary>
    public ShapeHistory ToHistory() => _wrapped;

    // ---- Constructors ----

    /// <summary>
    /// Collects the per-sub-shape answers of an algorithm.
    /// </summary>
    /// <remarks>
    /// A sub-shape is removed only where the algorithm says so (<paramref name="removed"/>) and it is neither still in
    /// <paramref name="result"/> nor modified. One the algorithm says nothing of, that isn't in the result, is left out of
    /// the record, so <see cref="Unaccounted"/> finds it: its fate isn't known. It was called removed before (kernel
    /// decision 74004), which hid what an algorithm failed to say. An algorithm that throws when asked about a kind it doesn't
    /// track is taken to have no answer for it.
    /// </remarks>
    internal static ModelHistory FromAlgorithm(Func<Shape, IEnumerable<Shape>> modified,
                                               Func<Shape, IEnumerable<Shape>> generated,
                                               Func<Shape, bool> removed,
                                               IEnumerable<Shape> inputs, Shape result)
    {
        var inputList = inputs.ToList();
        var entries = new List<ShapeHistoryEntry>();
        var present = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var sub in TrackedSubshapes([result]))
            present.Add(sub);
        foreach (var sub in TrackedSubshapes(inputList))
        {
            var mods = Answers(modified, sub);
            if (mods.Length > 0)
                entries.Add(new(sub, ShapeHistoryKind.Modified, [.. mods]));
            var gens = Answers(generated, sub).Where(IsSupportedType).ToArray();
            if (gens.Length > 0)
                entries.Add(new(sub, ShapeHistoryKind.Generated, [.. gens]));
            if (mods.Length == 0 && !present.Contains(sub) && removed(sub))
                entries.Add(new(sub, ShapeHistoryKind.Removed, []));
        }
        return new ModelHistory(ShapeHistory.Create(entries), inputList, []);
    }

    /// <summary>As the form above, of the history a kernel operation returned with <paramref name="result"/>.</summary>
    internal static ModelHistory FromAlgorithm(ShapeHistory history, IEnumerable<Shape> inputs, Shape result) =>
        FromAlgorithm(history.Modified, history.Generated, history.IsRemoved, inputs, result);

    /// <summary>
    /// As the form above, of an operation that replaces sub-shapes: a drafted face, or one moved by <c>OffsetFaces</c>, comes back
    /// on a new surface, and the kernel says it generated the new one, without calling it removed. It is gone all the same,
    /// so the record says both, and a chain of records doesn't go on naming it.
    /// </summary>
    internal static ModelHistory FromReplacing(ShapeHistory history, IEnumerable<Shape> inputs, Shape result)
    {
        var present = new HashSet<Shape>(TrackedSubshapes([result]), ShapeComparer.Same);
        return FromAlgorithm(s => Here(history.Modified(s)), s => Here(history.Generated(s)),
                             s => history.IsRemoved(s) || history.Generated(s).Any(g => g.Type == s.Type && present.Contains(g)), inputs, result).KeepingMakers();

        // A repair's own history leaves out the faces it rebuilt for a changed edge: what became of them is unknown, not a face
        // that isn't in the result. A solid turned forward is a new solid of the same faces, and stays named
        IEnumerable<Shape> Here(IEnumerable<Shape> images) =>
            images.Where(i => i.Type is not (ShapeKind.Face or ShapeKind.Edge or ShapeKind.Vertex) || present.Contains(i));
    }

    /// <summary>
    /// The record of moving a shape: each sub-shape modified into its moved self. A move keeps every TShape
    /// and changes the root Placement; each child is normalized by its root Placement so repeated instances keep
    /// their relative placements. Sub-shapes whose Placement didn't change are left untouched.
    /// </summary>
    public static ModelHistory FromRelocation(Shape before, Shape after)
    {
        var entries = new List<ShapeHistoryEntry>();
        var beforeToLocal = before.Placement.Inverted();
        var afterToLocal = after.Placement.Inverted();
        var placed = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (var sub in TrackedSubshapes([after]))
            placed[sub.Moved(afterToLocal)] = sub;
        foreach (var sub in TrackedSubshapes([before]))
        {
            var key = sub.Moved(beforeToLocal);
            if (placed.TryGetValue(key, out var moved) && !moved.IsSame(sub))
                entries.Add(new(sub, ShapeHistoryKind.Modified, [moved]));
        }
        return new ModelHistory(ShapeHistory.Create(entries), [before], []);
    }

    /// <summary>
    /// The records the given shapes carry from the operations that made them, merged into one, or null if
    /// none of them carries one.
    /// </summary>
    public static ModelHistory? Of<T>(IEnumerable<T> shapes) where T : IShape
    {
        var found = shapes.Select(s => s.AsShape().History).OfType<ModelHistory>().ToList();
        if (found.Count == 0)
            return null;
        if (found.Count == 1)
            return found[0];
        var merged = new ModelHistory(found.SelectMany(h => h.ExistingInputs), found.SelectMany(h => h.AddedInputs));
        foreach (var history in found)
            merged = merged.Merge(history);
        return merged;
    }

    /// <summary>
    /// The record of a step that ran on pieces made earlier in the same operation (a fuse of an extrusion's two halves, a
    /// split of one up to a face): the pieces' records, then the step's, answering for what the operation started from. A
    /// piece with no record is where the operation started; with none recorded, the step's record is the whole.
    /// </summary>
    internal static ModelHistory AfterSteps(IReadOnlyList<Shape> pieces, ModelHistory step) =>
        AfterSteps([.. pieces.Select(p => (p, p.History))], step);

    /// <summary>As the form above, of pieces whose records were read before the step ran: one that it leaves as it was has the
    /// step's own record from then on.</summary>
    internal static ModelHistory AfterSteps(IReadOnlyList<(Shape Piece, ModelHistory? Record)> pieces, ModelHistory step)
    {
        var earlier = new List<ModelHistory>();
        var before = new List<Shape>();
        var brought = new List<Shape>();
        foreach (var (piece, made) in pieces)
        {
            if (made is not { } record)
                before.Add(piece);
            else if (!earlier.Contains(record))
            {
                earlier.Add(record);
                before.AddRange(record.ExistingInputs);
                brought.AddRange(record.AddedInputs);
            }
        }
        if (earlier.Count == 0)
            return step;
        var chained = new ModelHistory(before, brought);
        foreach (var record in earlier)
            chained = chained.Merge(record);
        return chained.Merge(step);
    }

    // ---- Instance methods ----

    /// <summary>
    /// Whether this record answers for an operation's <paramref name="inputs"/>: what it starts from is some of them or
    /// their sub-shapes, and nothing else. A step that records nothing leaves a record starting from a shape made on the
    /// way, or from nothing (a clean's of an unrecorded shape), which would call everything new that came from the inputs.
    /// </summary>
    internal bool AnswersFor(IEnumerable<Shape> inputs)
    {
        // Usually it starts from the inputs themselves, which are among what is known below, so their sub-shapes needn't be
        // gathered (lane PRF, decision 3560)
        var inputList = inputs as IReadOnlyList<Shape> ?? [.. inputs];
        if (ExistingInputs.Count + AddedInputs.Count > 0
            && ExistingInputs.Concat(AddedInputs).All(s => inputList.Any(i => !i.IsDefault && i.IsSame(s))))
            return true;
        inputs = inputList;
        var known = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var input in inputs)
        {
            if (input.IsDefault)
                continue;
            known.Add(input);
            foreach (var type in (ReadOnlySpan<ShapeKind>)[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Wire, ShapeKind.Face, ShapeKind.Shell, ShapeKind.Solid])
                foreach (var sub in TopoUtil.Unique(input, type))
                    known.Add(sub);
        }
        var started = ExistingInputs.Concat(AddedInputs).ToList();
        return started.Count > 0 && started.All(known.Contains);
    }

    /// <summary>
    /// The sub-shapes of <paramref name="inputs"/> whose fate this record doesn't say: not among what it starts from, or
    /// neither still in <paramref name="result"/>, rebuilt or generated into something that is, nor removed. A record that
    /// leaves some unsaid would have them taken for gone and their rebuilt selves for new.
    /// </summary>
    internal List<Shape> Unaccounted(IEnumerable<Shape> inputs, Shape result, TrackedMemo? memo = null)
    {
        var started = new HashSet<Shape>(TrackedSubshapes(ExistingInputs.Concat(AddedInputs), memo), ShapeComparer.Same);
        var present = new HashSet<Shape>(TrackedSubshapes([result], memo), ShapeComparer.Same);
        var unsaid = new List<Shape>();
        foreach (var sub in TrackedSubshapes(inputs, memo))
        {
            // A solid is what holds the rest: the kernel's records name what became of its faces, edges and vertices,
            // seldom of the solid itself, and its fate says nothing of who made them
            if (sub.Type == ShapeKind.Solid)
                continue;
            if (!started.Contains(sub))
                unsaid.Add(sub);
            else if (!present.Contains(sub) && !IsRemoved(sub) && !Modified(sub).Any(present.Contains) && !Generated(sub).Any(present.Contains))
                unsaid.Add(sub);
        }
        return unsaid;
    }

    /// <summary>
    /// Whether this record says where every vertex, edge and face of <paramref name="kept"/> is in <paramref name="result"/>:
    /// each is still there, or was rebuilt into something that is. For an operation that keeps what it was given in some
    /// form (a profile an extrusion or sweep stands on, a face a thickening keeps as one side, the walls a shell keeps), one
    /// the record calls removed, or only generated something, was rebuilt without being named, and the record would call
    /// its rebuilt self new (decision 2763). A shape generated from it isn't it. With <paramref name="everyPiece"/>, each
    /// piece in the result of those and of <paramref name="alsoPiecesOf"/> (a shell's openings) must be named too
    /// (<see cref="NamesEveryPieceOf(IEnumerable{Shape}, Shape)"/>).
    /// </summary>
    internal bool KeepsAllOf(IEnumerable<Shape> kept, Shape result, bool everyPiece = false, IEnumerable<Shape>? alsoPiecesOf = null)
    {
        var resultSubs = TrackedSubshapes([result]);
        var keptSubs = TrackedSubshapes(kept);
        var present = new HashSet<Shape>(resultSubs, ShapeComparer.Same);
        foreach (var sub in keptSubs)
        {
            if (sub.Type == ShapeKind.Solid || present.Contains(sub))
                continue;
            if (!_wrapped.Modified(sub).Any(present.Contains))
                return false;
        }
        return !everyPiece || NamesEveryPieceOf(alsoPiecesOf is null ? keptSubs : [.. keptSubs, .. TrackedSubshapes(alsoPiecesOf)], resultSubs);
    }

    /// <summary>
    /// Whether every vertex, edge and face of <paramref name="result"/> that lies on one of <paramref name="given"/>'s, whole
    /// or in part, is named by this record: as that shape, or as rebuilt or generated from something given. A piece of what
    /// an operation was given that the record names nowhere would be called new, and its maker the operation, and
    /// <see cref="KeepsAllOf"/> doesn't see it when the record calls the whole removed (an edge between a shell's two
    /// openings, cut where the walls meet it), or names only another of its pieces (decision 2765). Only what the record
    /// names nowhere is measured, which is seldom anything: a shape it says was generated is taken at its word. Erring the
    /// other way, a new shape that merely lies on a given one drops the record, which is loud, not wrong.
    /// </summary>
    internal bool NamesEveryPieceOf(IEnumerable<Shape> given, Shape result) =>
        NamesEveryPieceOf(TrackedSubshapes(given), TrackedSubshapes([result]));

    private bool NamesEveryPieceOf(Shape[] givenSubs, Shape[] resultSubs)
    {
        var named = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var sub in givenSubs)
        {
            if (sub.Type == ShapeKind.Solid || !IsSupportedType(sub))
                continue;
            named.Add(sub);
            named.UnionWith(_wrapped.Modified(sub));
            named.UnionWith(_wrapped.Generated(sub));
        }
        // The given shapes' loose boxes, each made only when something the record names nowhere is to be measured against
        // it. A piece lies within what it is a piece of, so only a given shape whose box holds the piece's is measured: the
        // walls a thickening or a taper generates, which their records don't all name, reach past the profile's box
        BoundingBox?[]? boxes = null;
        foreach (var piece in resultSubs)
        {
            if (piece.Type == ShapeKind.Solid || named.Contains(piece))
                continue;
            boxes ??= new BoundingBox?[givenSubs.Length];
            var box = Kerf.Measurement.MeasureOperations.Bounds(piece, optimal: false).ValueOrFailure();
            for (int i = 0; i < givenSubs.Length; i++)
            {
                var sub = givenSubs[i];
                if (sub.Type != piece.Type)
                    continue;
                boxes[i] ??= Margined(Kerf.Measurement.MeasureOperations.Bounds(sub, optimal: false).ValueOrFailure());
                if (Holds(boxes[i]!.Value, box) && LiesOn(piece, sub))
                    return false;
            }
        }
        return true;
    }

    // A given shape's box with room for a piece's loose box to differ from its own a little: the tolerance, and a thousandth
    // of its size (too much room only measures more)
    private static BoundingBox Margined(BoundingBox box) =>
        box.IsEmpty ? box : box.Enlarged(OnTolerance + 1e-3 * box.Minimum.DistanceTo(box.Maximum));

    // Whether the box holds the piece's; a piece with no box is measured, erring loud
    private static bool Holds(BoundingBox box, BoundingBox piece) =>
        piece.IsEmpty || box.IsEmpty || box.Contains(piece.Minimum) && box.Contains(piece.Maximum);

    // How near a piece must be to lie on what it came from: ten times the modelling tolerance, as a piece cut from an edge
    // where an intersection meets it can sit a little off it, and catching too much only drops a record (loud)
    private const double OnTolerance = 10 * Constants.Tolerance;

    // Whether the result's piece lies on the given shape: a vertex at it, an edge along it (five points of it on it), a face
    // bounded by edges that all lie on it and with a point inside it on it too (a disc whose rim lies on a cylinder isn't
    // a piece of the cylinder)
    private static bool LiesOn(Shape piece, Shape on) => piece.Type switch
    {
        ShapeKind.Vertex => ((Vertex)piece).Point.DistanceTo(((Vertex)on).Point) <= OnTolerance,
        ShapeKind.Edge => !((Edge)piece).IsDegenerate && EdgeLiesOn((Edge)piece, on),
        ShapeKind.Face => TopoUtil.Unique(piece, ShapeKind.Edge).Select(e => (Edge)e).Where(e => !e.IsDegenerate).ToList() is { Count: > 0 } edges
                          && edges.All(e => EdgeLiesOn(e, on))
                          && (PointInside((Face)piece) is not { } inside || on.DistanceTo(inside) <= OnTolerance),
        _ => false,
    };

    private static readonly double[] Samples = [0.5, 0, 1, 0.25, 0.75];

    private static bool EdgeLiesOn(Edge edge, Shape on) => Samples.All(t => on.DistanceTo(edge.PositionAt(t)) <= OnTolerance);

    // A point inside the face: its centre, or a point of its surface's parameter range, whichever is on it first; none if
    // none is (a face only its edges are then tested by, which errs loud)
    private static Point3D? PointInside(Face face)
    {
        try
        {
            if (face.Center(CenterOf.Mass) is Point3D centre && TopoUtil.PointOnFace(face, centre))
                return centre;
            foreach (var (u, v) in ((double, double)[])[(0.5, 0.5), (0.25, 0.25), (0.75, 0.75), (0.25, 0.75), (0.75, 0.25)])
                if (TopoUtil.FacePosition(face, u, v) is var p && TopoUtil.PointOnFace(face, p))
                    return p;
        }
        catch (Exception e) when (e is ModelingException or InvalidOperationException || Failures.IsFailure(e))
        {
        }
        return null;
    }

    /// <summary>
    /// This record extended with the knowledge that <paramref name="before"/> was rebuilt into
    /// <paramref name="after"/>: for what an algorithm did but doesn't say.
    /// </summary>
    [Pure]
    public ModelHistory WithModified(Shape before, Shape after)
    {
        if (!IsSupportedType(before))
            return this;
        var history = ShapeHistory.Create([.. _wrapped.Entries, new(before, ShapeHistoryKind.Modified, [after])]);
        return new ModelHistory(history, ExistingInputs, AddedInputs, _keepsMakers);
    }

    /// <summary>
    /// This record extended with the knowledge that <paramref name="after"/> was made from <paramref name="before"/>, a
    /// sub-shape of another kind or a copy left beside it: for what an algorithm did but doesn't say.
    /// </summary>
    internal ModelHistory AddGenerated(Shape before, Shape after)
    {
        if (!IsSupportedType(before))
            return this;
        var history = ShapeHistory.Create([.. _wrapped.Entries, new(before, ShapeHistoryKind.Generated, [after])]);
        return new ModelHistory(history, ExistingInputs, AddedInputs, _keepsMakers);
    }

    /// <summary>
    /// This record extended with what each of <paramref name="made"/> was made from, a sub-shape of another kind or of its own
    /// (decision 2759). Rebuilt with the removals first: a merged record can name a sub-shape both removed and modified,
    /// and a kernel history built from its entries in their own order would drop the modification.
    /// </summary>
    internal ModelHistory AddingGenerated(IReadOnlyList<(Shape From, Shape Made)> made)
    {
        if (made.Count == 0)
            return this;
        var entries = _wrapped.Entries.ToList();
        var ordered = entries.Where(e => e.Kind == ShapeHistoryKind.Removed)
            .Concat(entries.Where(e => e.Kind == ShapeHistoryKind.Modified))
            .Concat(entries.Where(e => e.Kind == ShapeHistoryKind.Generated))
            .Concat(made.Where(m => IsSupportedType(m.From)).Select(m => new ShapeHistoryEntry(m.From, ShapeHistoryKind.Generated, [m.Made])));
        return new ModelHistory(ShapeHistory.Create(ordered), ExistingInputs, AddedInputs, _keepsMakers);
    }

    /// <summary>
    /// This record with the walls between a profile and its far copy named (decision 2759), for an operation that keeps
    /// each face it is given as one side and generates the other (a thickening): each edge's wall is the one face of the
    /// result bounded by both the edge, as kept, and the far edge it generated; each vertex's edge across, the one edge
    /// joining it, as kept, to the far vertex it generated. Found from what the record names and the result's topology, so
    /// never guessed: where either isn't exactly one, it is left unnamed, and so unrecorded.
    /// </summary>
    internal ModelHistory NamingWalls(IEnumerable<Face> profiles, Shape result)
    {
        var present = new HashSet<Shape>(TrackedSubshapes([result]), ShapeComparer.Same);
        var faces = result.Faces();
        var edges = result.Edges();
        var added = new List<(Shape, Shape)>();
        Shape? Near(Shape sub)
        {
            var near = Modified(sub).Where(present.Contains).Concat(present.Contains(sub) ? [sub] : []).Distinct(ShapeComparer.Same).ToList();
            return near.Count == 1 ? near[0] : null;
        }
        Shape? Far(Shape sub, Shape near)
        {
            var far = Generated(sub).Where(g => g.Type == sub.Type && present.Contains(g) && !g.IsSame(near)).Distinct(ShapeComparer.Same).ToList();
            return far.Count == 1 ? far[0] : null;
        }
        void Name(Shape from, Shape made)
        {
            if (!Modified(from).Concat(Generated(from)).Any(m => m.IsSame(made)))
                added.Add((from, made));
        }
        foreach (var profile in profiles)
        {
            foreach (var edge in profile.Edges())
            {
                if (Near(edge) is not { } near || Far(edge, near) is not { } far)
                    continue;
                var walls = faces.Where(f => f.Edges().Any(e => e.IsSame(near)) && f.Edges().Any(e => e.IsSame(far))).Select(f => (Shape)f).Distinct(ShapeComparer.Same).ToList();
                if (walls.Count == 1)
                    Name(edge, walls[0]);
            }
            foreach (var vertex in profile.Vertices())
            {
                if (Near(vertex) is not { } near || Far(vertex, near) is not { } far)
                    continue;
                var across = edges.Where(e => !e.IsDegenerate && e.Vertices().Any(v => v.IsSame(near)) && e.Vertices().Any(v => v.IsSame(far)))
                                  .Select(e => (Shape)e).Distinct(ShapeComparer.Same).ToList();
                if (across.Count == 1)
                    Name(vertex, across[0]);
            }
        }
        return AddingGenerated(added);
    }

    /// <summary>
    /// This record with what it says each of <paramref name="sources"/> was modified into said as generated from it instead:
    /// for an operation whose result there lies wholly beside the source rather than being it trimmed (an outward shell's
    /// rim round an opening, decision 2758). Rebuilt with the removals first, as <see cref="AddingGenerated"/> is.
    /// </summary>
    internal ModelHistory GeneratingInsteadOfModifying(IReadOnlyCollection<Shape> sources)
    {
        var from = new HashSet<Shape>(sources, ShapeComparer.Same);
        var entries = _wrapped.Entries.ToList();
        var turned = entries.Where(e => e.Kind == ShapeHistoryKind.Modified && from.Contains(e.Initial))
                            .Select(e => new ShapeHistoryEntry(e.Initial, ShapeHistoryKind.Generated, e.Results)).ToList();
        if (turned.Count == 0)
            return this;
        var ordered = entries.Where(e => e.Kind == ShapeHistoryKind.Removed)
            .Concat(entries.Where(e => e.Kind == ShapeHistoryKind.Modified && !from.Contains(e.Initial)))
            .Concat(entries.Where(e => e.Kind == ShapeHistoryKind.Generated))
            .Concat(turned)
            .Concat(sources.Where(IsSupportedType).Select(s => new ShapeHistoryEntry(s, ShapeHistoryKind.Removed, [])));
        return new ModelHistory(ShapeHistory.Create(ordered), ExistingInputs, AddedInputs, _keepsMakers);
    }

    /// <summary>This record extended with the operation that came after it.</summary>
    public ModelHistory Merge(ModelHistory? later)
    {
        if (later is null)
            return this;
        var chained = later._keepsMakers ? ThenKeepingMakers(_wrapped, later._wrapped) : _wrapped.Then(later._wrapped);
        return new ModelHistory(WithoutFalseRemovals(chained, later), ExistingInputs, AddedInputs, _keepsMakers || later._keepsMakers);
    }

    // The kernel's chain, as OCCT's, calls a shape removed once all that was generated from it is gone, though the shape itself may
    // stand: the bottom of a hollowed box whose cavity is filled again. Here it is removed only if one of the two records says so,
    // where it was still there for the later step to start from, or stands as what it was rebuilt into (kernel decision 74001).
    // One the earlier step left behind without saying so stays removed
    private ShapeHistory WithoutFalseRemovals(ShapeHistory chained, ModelHistory later)
    {
        var doubtful = _wrapped.Entries.Where(e => e.Kind == ShapeHistoryKind.Generated).Select(e => e.Initial)
            .Where(s => chained.IsRemoved(s) && !_wrapped.IsRemoved(s) && !later._wrapped.IsRemoved(s)).ToHashSet(ShapeComparer.Same);
        if (doubtful.Count == 0)
            return chained;
        var there = new HashSet<Shape>(TrackedSubshapes(later.ExistingInputs.Concat(later.AddedInputs)), ShapeComparer.Same);
        doubtful.RemoveWhere(s => chained.Modified(s).Count == 0 && !there.Contains(s));
        if (doubtful.Count == 0)
            return chained;
        var kept = chained.Entries.Where(e => e.Kind != ShapeHistoryKind.Removed || !doubtful.Contains(e.Initial)).ToList();
        return ShapeHistory.Create([.. kept.Where(e => e.Kind == ShapeHistoryKind.Removed), .. kept.Where(e => e.Kind != ShapeHistoryKind.Removed)]);
    }

    // The kernel's chain, which of a shape both gone and the maker of others keeps one alone, done in two so that both stay: first
    // what the makers made, then that they are gone
    private static ShapeHistory ThenKeepingMakers(ShapeHistory first, ShapeHistory next)
    {
        var entries = next.Entries.ToList();
        bool Maker(ShapeHistoryEntry e) => e.Kind == ShapeHistoryKind.Removed && next.Generated(e.Initial).Count > 0;
        var makers = entries.Where(Maker).ToList();
        var chained = makers.Count == 0 ? first.Then(next)
            : first.Then(ShapeHistory.Create(entries.Where(e => !Maker(e)))).Then(ShapeHistory.Create(makers));
        // One the first step made is gone from its makers' images now; one it left alone, or made others from itself, is to be
        // said gone itself
        var made = new HashSet<Shape>(first.Entries.SelectMany(e => e.Results), ShapeComparer.Same);
        var gone = entries.Where(e => e.Kind == ShapeHistoryKind.Removed && !made.Contains(e.Initial) && !chained.IsRemoved(e.Initial)
                                      && chained.Modified(e.Initial).Count == 0).ToList();
        if (gone.Count == 0)
            return chained;
        var all = chained.Entries.ToList();
        return ShapeHistory.Create([.. all.Where(e => e.Kind == ShapeHistoryKind.Removed), .. gone, .. all.Where(e => e.Kind != ShapeHistoryKind.Removed)]);
    }

    /// <summary>This record, saying which inputs were already there and which were brought in.</summary>
    public ModelHistory WithInputs(IEnumerable<Shape> existingInputs, IEnumerable<Shape> addedInputs) =>
        new(_wrapped, existingInputs, addedInputs, _keepsMakers);   // the kernel's history is immutable, so it is shared

    // Two threads that both work it out make equal traces, and whichever is kept answers the same
    private Traced Traces
    {
        get
        {
            if (Volatile.Read(ref _traces) is { } kept)
                return kept;
            var made = new Traced(new ShapeTrace(this, ExistingInputs), new ShapeTrace(this, AddedInputs));
            return Interlocked.CompareExchange(ref _traces, made, null) ?? made;
        }
    }

    /// <summary>
    /// Did the operation bring this sub-shape of the result in, or create it? A sub-shape that descends from
    /// something brought in, untouched or rebuilt, is last, including one that also descends from what was there
    /// before. One that descends only from what was there before is not. One the record can't attribute to any
    /// input is new, and so last.
    /// </summary>
    public bool IsLast(Shape shape)
    {
        var (before, brought) = Traces;
        if (brought.IsUntouched(shape) || brought.IsModified(shape))
            return true;
        return !(before.IsUntouched(shape) || before.IsModified(shape));
    }

    /// <summary>Did this sub-shape of the result exist in no input, in any form?</summary>
    public bool IsNew(Shape shape)
    {
        var (before, brought) = Traces;
        foreach (var trace in new[] { brought, before })
            if (trace.IsUntouched(shape) || trace.IsModified(shape))
                return false;
        return true;
    }

    /// <summary>What an input sub-shape was rebuilt into, if anything.</summary>
    public ImmutableArray<Shape> Modified(Shape shape)
    {
        if (!IsSupportedType(shape))
            return [];
        return [.. _wrapped.Modified(shape)];
    }

    /// <summary>What was made from an input sub-shape, if anything.</summary>
    public ImmutableArray<Shape> Generated(Shape shape)
    {
        if (!IsSupportedType(shape))
            return [];
        return [.. _wrapped.Generated(shape)];
    }

    /// <summary>
    /// Was an input sub-shape removed by the operation? False too for one whose fate isn't known: that one isn't in the result
    /// either, and <see cref="Modified"/> and <see cref="Generated"/> give nothing for it.
    /// </summary>
    public bool IsRemoved(Shape shape) => IsSupportedType(shape) && _wrapped.IsRemoved(shape);

    /// <summary>The kinds of sub-shape a history records (OCCT's <c>BRepTools_History::IsSupportedType</c>).</summary>
    internal static bool IsSupportedType(Shape shape) => !shape.IsDefault && TrackedTypes.Contains(shape.Type);

    /// <summary>The record indexed from the result's side for the given inputs.</summary>
    public ShapeTrace TraceOf(IEnumerable<Shape> inputs) => new(this, inputs);

    /// <summary>
    /// Every distinct vertex, edge, face and solid of the given shapes, each shape's own read from <paramref name="memo"/>
    /// where one is given (lane PRF3, decision 3566). With one shape the array may be the memo's, shared with the step's
    /// other readers, so it is read, never written.
    /// </summary>
    internal static Shape[] TrackedSubshapes(IEnumerable<Shape> shapes, TrackedMemo? memo = null)
    {
        // One shape, as most calls ask (a result, an input): each kind's distinct sub-shapes in turn, already distinct by
        // IsSame, and none the same as one of another kind, so the set below would keep them all, in this order (lane PRF,
        // decision 3560)
        if (shapes is IReadOnlyList<Shape> { Count: 1 } single)
            return single[0].IsDefault ? [] : memo is not null ? memo.Of(single[0]) : TrackedSubshapesOf(single[0]);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        var found = new List<Shape>();
        foreach (var shape in shapes)
        {
            if (shape.IsDefault)
                continue;
            // A shape's own, in the same order as the kinds one at a time below: its vertices, edges, faces, then solids
            if (memo is not null)
            {
                foreach (var sub in memo.Of(shape))
                    if (seen.Add(sub))
                        found.Add(sub);
                continue;
            }
            foreach (var type in TrackedTypes)
                foreach (var sub in TopoUtil.Unique(shape, type))
                    if (seen.Add(sub))
                        found.Add(sub);
        }
        return [.. found];
    }

    // The vertices, edges, faces and solids of one shape, each kind in the order exploration first reaches them, as
    // TrackedTypes orders the kinds
    private static Shape[] TrackedSubshapesOf(Shape shape)
    {
        var (vertices, edges, faces, solids) = (shape.AllVertices(), shape.AllEdges(), shape.AllFaces(), shape.AllSolids());
        var all = new Shape[vertices.Length + edges.Length + faces.Length + solids.Length];
        int n = 0;
        foreach (var vertex in vertices)
            all[n++] = vertex.AsShape();
        foreach (var edge in edges)
            all[n++] = edge.AsShape();
        foreach (var face in faces)
            all[n++] = face.AsShape();
        foreach (var solid in solids)
            all[n++] = solid.AsShape();
        return all;
    }

    /// <summary>
    /// Each shape's tracked sub-shapes (<see cref="TrackedSubshapesOf"/>), worked out once for one step's lineage and read
    /// again by its other questions (lane PRF3, decision 3566). A cut's lineage asked the target's five times and the result's
    /// twice, each a fresh exploration of the same shape giving the same sub-shapes in the same order. Keyed by the shape
    /// itself (same TShape, placement and orientation: <see cref="Shape.Equals(Shape)"/>), as sub-shapes are explored through
    /// both. Made by the step's lineage and dropped with it, on its thread: nothing kept after, nothing shared.
    /// </summary>
    internal sealed class TrackedMemo
    {
        private readonly Dictionary<Shape, Shape[]> _of = new(EqualityComparer<Shape>.Default);

        /// <summary>The shape's tracked sub-shapes: an array shared with the step's other readers, read, never written.</summary>
        public Shape[] Of(Shape shape)
        {
            if (!_of.TryGetValue(shape, out var subs))
                _of[shape] = subs = TrackedSubshapesOf(shape);
            return subs;
        }
    }

    /// <summary>What an algorithm says about one sub-shape, or nothing if it won't say.</summary>
    private static Shape[] Answers(Func<Shape, IEnumerable<Shape>> query, Shape shape)
    {
        try
        {
            return [.. query(shape)];
        }
        catch (Exception e) when (Failures.IsFailure(e))
        {
            return [];
        }
    }
}

/// <summary>
/// The record of a <see cref="ModelHistory"/> read from the result's side. Built for a set of inputs, it answers
/// for any sub-shape of the result whether it was one of those inputs' sub-shapes left untouched, was modified
/// from one, or was generated from one.
/// </summary>
public sealed class ShapeTrace
{
    private readonly HashSet<Shape> _untouched = new(ShapeComparer.Same);
    private readonly Dictionary<Shape, Shape> _modifiedFrom = new(ShapeComparer.Same);
    private readonly Dictionary<Shape, Shape> _generatedFrom = new(ShapeComparer.Same);

    internal ShapeTrace(ModelHistory history, IEnumerable<Shape> inputs)
    {
        foreach (var sub in ModelHistory.TrackedSubshapes(inputs))
        {
            _untouched.Add(sub);
            foreach (var shape in history.Modified(sub))
                _modifiedFrom[shape] = sub;
            foreach (var shape in history.Generated(sub))
                _generatedFrom[shape] = sub;
        }
    }

    /// <summary>Was this result sub-shape an input sub-shape, unchanged?</summary>
    public bool IsUntouched(Shape shape) => _untouched.Contains(shape);

    /// <summary>Was this result sub-shape rebuilt from an input sub-shape?</summary>
    public bool IsModified(Shape shape) => _modifiedFrom.ContainsKey(shape);

    /// <summary>Was this result sub-shape made from an input sub-shape of another kind?</summary>
    public bool IsGenerated(Shape shape) => _generatedFrom.ContainsKey(shape);

    /// <summary>Did this result sub-shape come from the inputs in any way?</summary>
    public bool IsDescendant(Shape shape) => IsUntouched(shape) || IsModified(shape) || IsGenerated(shape);
}
