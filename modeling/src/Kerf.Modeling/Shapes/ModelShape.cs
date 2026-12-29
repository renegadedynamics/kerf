using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// The base of the modelling layer's objects, <see cref="Part"/>, <see cref="Sketch"/>, <see cref="Curve"/> and
/// <see cref="Assembly"/>: a kernel shape with what a topological shape can't carry, its label, colour and construction
/// flag, and the record of the operation that made it.
/// </summary>
/// <remarks>
/// <para>
/// An object is immutable, and goes wherever a shape goes: it converts implicitly to <see cref="Kerf.Topology.Shape"/>, and
/// the extension members on shapes are on it too. Its operations keep its class, so <c>box.Moved(loc)</c> is a <c>Box</c>
/// (see <see cref="ModelShapeOperations"/>).
/// </para>
/// <para>
/// <b>Threads:</b> an object may be shared between threads without a lock, and any number of operations may read it at
/// once (measure, select, fillet, cut, mesh, draw, export): each gives what it gives alone, and the object is unchanged
/// after. The ambient cancellation (<c>Cancellation.Use</c>) applies to the flow that opened it and the tasks started from
/// it, until disposed (the guide, section 9). An object carries the warnings of the steps that made it
/// (<see cref="Warnings"/>), which don't affect equality.
/// </para>
/// </remarks>
public abstract partial class ModelShape : IShape3D, IEquatable<ModelShape>
{
    private Shape _shape;
    // The root Placement the history describes: the shape's Placement when it was recorded. A relocated copy shares
    // the record, so selection maps its sub-shapes back by the difference between this and its own.
    private Placement? _historyAt;
    // Who made each sub-shape, keyed where the history is (_historyAt): worked out as the operation ran (Lineage)
    private Lineage? _lineage;
    // The refinement of every sub-shape's key by the moves made of this object since its lineage was worked out (decision
    // 2759, round 4): a move makes a copy that may be used beside the original, so its sub-shapes are told apart from the
    // original's. One small chain for the object, not one a sub-shape
    private CopyPath? _path;

    // The warnings of the step that made this object and of its inputs' steps, null where none warned (decision 3032)
    private WarningHistory? _warnings;

    // How sure this object is, as the step that made it stated (decision 3430), null where no step stated anything
    // (ShapeAssurance.Unstated); and Verify's result, once asked, null until then (a Result<ShapeAssurance>, set once)
    private ShapeAssurance? _assurance;
    private object? _verified;

    // Where this object's geometry has gone, rigidly, since its constructor worked out the positions it keeps (a polygon's
    // points, a slot's centre): composed by every move, locate and rigid transformation that keeps the class, so those
    // positions are read through it and stay true; null for none, so an unmoved object's positions are its own to the bit
    // (decision 3120). Reset by AsBaseKind, after a transformation that isn't rigid, as a base kind keeps no positions
    private Transform3D? _sinceBuilt;

    // The tags on this object's vertices, edges and faces, answering only while its shape is the one they were put on or a
    // placement of it (TagTable.AnswersFor); null for none (decision 3401)
    private TagTable? _tags;

    // The step this object's shape was made in, null outside any: a step reading it tells an object it was given from one it
    // made on the way (WarningLog.ReadShape)
    private WarningLog.Place _madeIn = WarningLog.Here;

    private protected ModelShape(Shape? shape, string label = "", Color? color = null)
    {
        _shape = shape is { } s ? TopoUtil.Downcast(s) : TopoUtil.EmptyCompound();
        Label = label;
        Color = color;
    }

    /// <summary>
    /// An object built by its constructor as a step of its own: <paramref name="build"/> makes its shape, and the warnings
    /// raised meanwhile are the object's (<see cref="WarningHistory"/>), or, where it fails, the failure's.
    /// </summary>
    private protected ModelShape(Func<Shape> build, string label = "", Color? color = null)
    {
        Shape shape;
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            shape = Failures.WarningsOnFailure(log, build);
        _shape = TopoUtil.Downcast(shape);
        Failures.CheckAsBuilt(_shape, log);
        Label = label;
        Color = color;
        _warnings = WarningHistory.Of(log.Raised, log.Inputs, log.Met);
        _assurance = ShapeAssurance.AfterStep(log, null);
        TagsAsBuilt(log.Tagged);
    }

    /// <summary>
    /// Runs the rest of a constructor's work (<paramref name="body"/>) as part of its step: what it warns is the object's
    /// own too, after what building its shape warned.
    /// </summary>
    private protected void Constructing(Action body)
    {
        WarningLog.Collector log;
        using (log = WarningLog.Open())
            Failures.WarningsOnFailure(log, () => { body(); return 0; });
        if (log.Raised.Count > 0 || log.Inputs.Count > 0)
        {
            // One step's warnings, building's and the body's, alike ones merged as a step merges them
            var own = new WarningLog.Collector(null, handOn: false);
            foreach (var warning in (IEnumerable<Diagnostic>)[.. _warnings?.Own ?? [], .. log.Raised])
                own.Add(warning);
            _warnings = WarningHistory.Of(own.Raised, [.. _warnings?.Inputs ?? [], .. log.Inputs], [.. own.Met, .. log.Met]);
        }
        // What the rest stated is the step's too (decision 3430)
        if (log.Stated is not null || log.AssuranceInputs.Count > 0)
            _assurance = ShapeAssurance.Constructed(_assurance, log);
        TagsAsBuilt(log.Tagged);
    }

    // Made round shapes as they are, outside any step: as sure as the least sure object they were selected from (decision 84502)
    private protected void Around<T>(IEnumerable<T> shapes) where T : IShape => _assurance = ShapeAssurance.Around(shapes);

    private protected void AroundObjects(IEnumerable<ModelShape> objects) =>
        _assurance = ShapeAssurance.Around([.. objects.Where(o => !TopoUtil.IsNothing(o.ShapeHeld))]);

    /// <summary>The kernel shape this object holds.</summary>
    public Shape Shape
    {
        get
        {
            Taken();
            return _shape;
        }
    }

    /// <inheritdoc/>
    Shape IShape.AsShape() => Shape;

    /// <summary>The kernel shape this object holds.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="model"/> is null.</exception>
    public static implicit operator Shape(ModelShape model)
    {
        LayerArgumentNullException.ThrowIfNull(model);
        return model.Shape;
    }

    /// <summary>The kernel shape this object holds, read without the step running taking the object in (<see cref="Shape"/> does).</summary>
    internal Shape ShapeHeld => _shape;

    /// <summary>Takes this object in to the step running (<see cref="Taken"/>), where its shape was read before the step.</summary>
    internal void TakeIn() => Taken();

    // A step running that reads this object's shape takes it in: what it makes carries this object's warnings among its
    // inputs'. Free for an object with none
    private void Taken()
    {
        if (_warnings is { } warnings)
            WarningLog.Read(warnings);
        // What the step makes is no surer than this object (decision 3430)
        WarningLog.ReadAssurance(_assurance ?? ShapeAssurance.Unstated);
        WarningLog.ReadShape(_shape, _madeIn);
        // A tagged object, or one made from tagged ones: what the step makes says what became of its tags (decision 77001)
        if (_tags is { IsBare: false })
            WarningLog.ReadTagged(this);
    }

    /// <summary>
    /// The warnings of the step that made this object and of the steps before it, by the objects each took in, earlier
    /// steps' first, each once (<see cref="WarningHistory"/>): a Boolean retried with a fuzzy value, an offset that left a
    /// face out, a font put in for one that isn't installed, and any info, a diagnostic of <see cref="Severity.Info"/> that
    /// needs no attention (a Boolean made again and closed exactly). Empty where none warned.
    /// </summary>
    /// <remarks>
    /// Each warning is the same <see cref="Diagnostic"/> instance on every object that carries it (decision 3372).
    /// The warnings of the step that made it are the same, in the same order, as those of the result of that step, where
    /// it returned one (<c>Operations.Fillet(…).Diagnostics</c>): a caller reading both meets them twice, so it reads one.
    /// They don't affect equality: two objects of the same shape are equal whatever they warn of. A warning's
    /// <c>Diagnostic.Shapes</c> are as they were when it was raised, and may be gone from this object.
    /// </remarks>
    public ImmutableArray<Diagnostic> Warnings => _warnings?.All() ?? [];

    /// <summary>
    /// The warnings of the step that made this object (<see cref="WarningHistory.Own"/>) and the histories of the objects it
    /// took in (<see cref="WarningHistory.Inputs"/>), as a tree: <see cref="Warnings"/> is all of it, flattened. A caller
    /// showing a step's own warnings beside its inputs' (an app's history of the model) reads this.
    /// </summary>
    public WarningHistory WarningHistory => _warnings ?? WarningHistory.None;

    /// <summary>The history this object's warnings are, or null.</summary>
    internal WarningHistory? WarningsHeld => _warnings;

    /// <summary>
    /// How sure this object is, and why (decision 3430; the guide, "How sure is a result"): its class
    /// (<see cref="ShapeAssurance.Class"/>, the least sure of the step that made it and of the objects that step took in), the
    /// figures, tolerances and checks that step stated, and its inputs' assurances. What the step already computed: reading
    /// it costs nothing. <see cref="ShapeAssurance.Unstated"/> (Unverified) where no step stated anything, as for an object
    /// made around a kernel shape. One made around a selection from objects (<c>new Part(part.Solids())</c>), or an assembly, is
    /// as sure as the least sure of them (decision 84502).
    /// </summary>
    /// <remarks>
    /// A kernel shape given to an operation where an object goes (a face selected from a part) carries no assurance: the
    /// step counts it as given data, and its result's class says how sure the step's own work is. Pass the object itself to
    /// carry its class on.
    /// </remarks>
    public ShapeAssurance Assurance => _assurance ?? ShapeAssurance.Unstated;

    /// <summary>The assurance this object holds, or null.</summary>
    internal ShapeAssurance? AssuranceHeld => _assurance;

    /// <summary>A copy of this object whose assurance is <paramref name="assurance"/>, or this object if it is already.</summary>
    internal ModelShape WithAssurance(ShapeAssurance? assurance)
    {
        if (ReferenceEquals(assurance, _assurance))
            return this;
        var copy = (ModelShape)MemberwiseClone();
        copy._assurance = assurance;
        copy._verified = null;
        return copy;
    }

    /// <summary>
    /// The independent audit of this object's assurance (decision 3430; the guide, "How sure is a result"): every figure
    /// stated about it measured again, densely and by other means (every knot span, every peak refined), and every edge's
    /// distance from its faces proved where the proof models its curves and surfaces (decision 3434), else measured. It
    /// upgrades what the audit settles (an imported shape, a Boolean's section edges proved: Proved; a figure stated
    /// "at least" measured densely: Measured) and downgrades what it refutes, loudly: a figure found understated, or an
    /// edge proved further from a face than its tolerance, is the warning <see cref="ModelingDiagnostics.AssuranceUnderstated"/>
    /// and makes the class Unverified.
    /// </summary>
    /// <returns>The audited assurance (<see cref="ShapeAssurance.IsVerified"/>), with any warnings; cached on this object,
    /// so a second call costs nothing.</returns>
    /// <remarks>
    /// Costs about as much as the operations that made the object again, or more (each edge's proof is about a Boolean's
    /// work), so it is never run unless asked. It hears the cancellation in force (<c>Cancellation.Use</c>); a cancelled audit
    /// throws and is not cached. An edge whose proof spends its budget is measured instead, and the warning
    /// <see cref="ModelingDiagnostics.AssuranceDowngraded"/> says so. The faces of a step's figures that are no longer in this
    /// object (cut away later) aren't measured again; their figures stand as stated.
    /// </remarks>
    public Result<ShapeAssurance> Verify()
    {
        if (Volatile.Read(ref _verified) is Result<ShapeAssurance> done)
            return done;
        var result = AssuranceAudit.Verify(this);
        return (Result<ShapeAssurance>)(Interlocked.CompareExchange(ref _verified, result, null) ?? result);
    }

    /// <summary>A copy of this object whose warnings are <paramref name="warnings"/>, or this object if they are already.</summary>
    internal ModelShape WithWarnings(WarningHistory? warnings)
    {
        if (ReferenceEquals(warnings, _warnings))
            return this;
        var copy = (ModelShape)MemberwiseClone();
        copy._warnings = warnings;
        return copy;
    }

#pragma warning disable CS1591 // The object for a kernel shape: of its dimension, or a leaf of an assembly
    public static implicit operator ModelShape(Shape shape) => For(shape);
    public static implicit operator ModelShape(Vertex shape) => For(shape);
    public static implicit operator ModelShape(Edge shape) => For(shape);
    public static implicit operator ModelShape(Wire shape) => For(shape);
    public static implicit operator ModelShape(Face shape) => For(shape);
    public static implicit operator ModelShape(Shell shape) => For(shape);
    public static implicit operator ModelShape(Solid shape) => For(shape);
    public static implicit operator ModelShape(Compound shape) => For(shape);
    public static explicit operator Vertex(ModelShape model) => OnlyShape(model).As<Vertex>();
    public static explicit operator Edge(ModelShape model) => OnlyShape(model).As<Edge>();
    public static explicit operator Wire(ModelShape model) => OnlyShape(model).As<Wire>();
    public static explicit operator Face(ModelShape model) => OnlyShape(model).As<Face>();
    public static explicit operator Shell(ModelShape model) => OnlyShape(model).As<Shell>();
    public static explicit operator Solid(ModelShape model) => OnlyShape(model).As<Solid>();
    public static explicit operator Compound(ModelShape model) => model.Shape.As<Compound>();
#pragma warning restore CS1591

    // A box is a part, and a part holds a compound: (Solid)new Box(1, 1, 1) means the one solid in it
    private static Shape OnlyShape(ModelShape model)
    {
        Shape shape = model.Shape;
        while (shape.IsCompound() && shape.ChildShapes() is { Count: 1 } children)
            shape = children[0];
        return shape;
    }

    /// <summary>The object for a kernel shape: a <see cref="Part"/> of solids, a <see cref="Sketch"/> of faces, a <see cref="Curve"/> of edges, or else an <see cref="Assembly"/> leaf.</summary>
    public static ModelShape For(Shape shape) => shape.Dim switch
    {
        3 => new Part(shape),
        2 => new Sketch(shape),
        1 => new Curve(shape),
        _ => new Assembly(shape),
    };

    /// <summary>The user-assigned label.</summary>
    public string Label { get; private set; }

    /// <summary>The object's colour, if it has one.</summary>
    public Color? Color { get; private set; }

    /// <summary>Whether the object is construction geometry, used to place others rather than as part of the result.</summary>
    public bool ForConstruction { get; private set; }

    /// <summary>
    /// The length units the STEP file this object was read from declares, by the names it gives them ("INCH",
    /// "millimetre"; "" for a unit it converts without naming), each once, in the order met: its lengths were converted
    /// from them to millimetres (the kernel's decisions 2707 and 2815). Set on the root of what <c>ImportStep</c> returns
    /// and kept as it is moved, turned, located, labelled or coloured, which share its geometry; empty otherwise, and on
    /// every object an operation makes from it with new geometry: a scale and a Boolean, and a mirror too, which builds a
    /// mirrored copy of the geometry though it changes no length (decision 2816: one rule, by what is built, not by
    /// which transformations happen to keep lengths).
    /// </summary>
    public System.Collections.Immutable.ImmutableArray<string> FileUnits { get; private set; } = [];

    /// <summary>
    /// What the operation that made this object did to its inputs' sub-shapes, by the kernel's own record of it. Used by
    /// <see cref="Select.Last"/> and <see cref="Select.New"/>.
    /// </summary>
    /// <remarks>
    /// The objects (<see cref="Box"/>, <see cref="Rectangle"/>, <see cref="Line"/>…) have a record with no inputs, as
    /// everything in them is new; the Booleans, <c>Extrude</c> without a taper, <c>Revolve</c>, <c>Loft</c>, a solid's
    /// <c>Offset</c> without openings, <c>Mirror</c>, <c>Fillet</c>, <c>Chamfer</c> and <c>Draft</c> record what they did. A
    /// tapered <c>Extrude</c> keeps its record only where it names what became of every part of the profile. Null for an
    /// object that was given its shape (<c>new Part(solid)</c>, an import) or made by an operation that records nothing: a
    /// shell (<c>Offset</c> with openings), <c>Sweep</c>, <c>Thicken</c>, a sketch's or curve's <c>Offset</c>, a <c>Loft</c>
    /// without its clean, <c>Split</c>, <c>Scale</c>, <c>Section</c>, <c>ToSplines</c> and the like. Then <see cref="Select.Last"/> and
    /// <see cref="Select.New"/> fail with <see cref="ModelingDiagnostics.NoHistory"/>: what the operation made is unknown.
    /// What a step before this one made is asked with <see cref="FacesMadeBy(ModelShape, MadeByIncluding)"/> and its kin.
    /// </remarks>
    public ModelHistory? History { get; private set; }

    /// <summary>Who made each sub-shape of this object, if it is known (<see cref="FacesMadeBy(ModelShape, MadeByIncluding)"/>).</summary>
    internal Lineage? Lineage => _lineage;

    /// <summary>The kind of shape held: a compound for an empty object.</summary>
    public ShapeKind ShapeType => TopoUtil.IsNothing(_shape) ? ShapeKind.Compound : _shape.Type;

    /// <summary>The dimension of the object's contents: 3 for a part, 2 for a sketch, 1 for a curve, or null if mixed.</summary>
    internal virtual int? Dimension => TopoUtil.Dim(_shape);

    /// <summary>The zero of this class: nothing of a Box is a Part.</summary>
    internal abstract ModelShape MakeZero();

    // ---- Copies ----

    /// <summary>
    /// A copy of this object around an already placed kernel shape: the same class and attributes, holding
    /// <paramref name="shape"/> rather than a copy of the geometry. The history is kept, as a relocated copy shares it.
    /// </summary>
    internal ModelShape Placed(Shape shape)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy._shape = shape;
        return copy;
    }

    /// <summary>
    /// The rigid transformation this object's geometry has had since its constructor worked out the positions it keeps,
    /// or null for none (decision 3120). A class keeping a position (<c>Polygon.Points</c>, <c>Text.TextPath</c>) reads
    /// it through <see cref="SinceBuiltPoint"/> or this.
    /// </summary>
    internal Transform3D? SinceBuilt => _sinceBuilt;

    /// <summary>A position this object's constructor worked out, where it is now (decision 3120).</summary>
    internal Point3D SinceBuiltPoint(Point3D point) => _sinceBuilt is { } moved ? point.Transformed(moved) : point;

    /// <summary>A curve this object's constructor was given or worked out, where it is now (decision 3120): moved where
    /// the transformation keeps handedness, else transformed with its geometry copied, as a mirror is.</summary>
    internal IShape1D SinceBuiltCurve(IShape1D curve)
    {
        if (_sinceBuilt is not { } moved)
            return curve;
        Shape shape = curve.AsShape();
        Shape placed = moved.IsNegative ? ShapeTransforms.Apply(shape, moved).Shape : shape.Moved(Placement.FromTransform(moved));
        return curve is ModelShape model ? (IShape1D)model.Rewrapped(placed, rigid: true).MovedSinceBuilt(moved) : (IShape1D)TopoUtil.Typed(placed);
    }

    /// <summary>
    /// This object moved rigidly by <paramref name="delta"/> (already applied to its shape): the transformation since it was
    /// built composed with it, so the positions it keeps follow (decision 3120). The identity changes nothing.
    /// </summary>
    internal ModelShape MovedSinceBuilt(in Transform3D delta)
    {
        if (delta.Form == TransformForm.Identity)
            return this;
        var copy = (ModelShape)MemberwiseClone();
        copy._sinceBuilt = _sinceBuilt is { } before ? delta.Multiplied(before) : delta;
        return copy;
    }

    /// <summary>Sets, in a constructor, the transformation its own construction applied after working out its positions:
    /// a sketch object's alignment and turn (decision 3121).</summary>
    private protected void BuiltMoved(in Transform3D moved)
    {
        if (moved.Form != TransformForm.Identity)
            _sinceBuilt = moved;
    }

    /// <summary>
    /// This object as its base kind (<see cref="MakeZero"/>'s class: a Box as a Part, a Polygon as a Sketch), or itself if it
    /// is one (with no transformation since built): for a transformation that keeps no stored position true (a scale, a general matrix, splines; decision 3119).
    /// Every field is kept, the shape, label, colour, history, lineage and warnings among them (<c>ModelShapeFieldsTests</c>
    /// guards that a field added later is too), but the transformation since built, as a base kind keeps no positions.
    /// </summary>
    internal ModelShape AsBaseKind()
    {
        var based = MakeZero();
        if (based.GetType() == GetType())
        {
            if (_sinceBuilt is null)
                return this;
            var copy = (ModelShape)MemberwiseClone();
            copy._sinceBuilt = null;
            copy._verified = null;
            return copy;
        }
        based._shape = _shape;
        // The shape is the same one, so it was made where it was: one given to a step that takes it as its base kind is still given (WarningLog.ReadShape)
        based._madeIn = _madeIn;
        based._historyAt = _historyAt;
        based._lineage = _lineage;
        based._path = _path;
        based._warnings = _warnings;
        based._assurance = _assurance;
        // A base kind follows a transformation that isn't rigid: the audit of the geometry before it isn't this one's
        based._verified = null;
        based._sinceBuilt = null;
        based._tags = _tags;
        based.Label = Label;
        based.Color = Color;
        based.ForConstruction = ForConstruction;
        based.FileUnits = FileUnits;
        based.History = History;
        return based;
    }

    /// <summary>
    /// A copy of this object around new geometry: the same class and attributes, without a history. Its assurance is kept
    /// only where <paramref name="rigid"/> says the geometry is this object's moved rigidly or scaled (decision 3430);
    /// otherwise the step making it says what it is.
    /// </summary>
    internal ModelShape Rewrapped(Shape shape, bool rigid = false)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy._shape = TopoUtil.Downcast(shape);
        copy._madeIn = WarningLog.Here;
        copy._verified = null;
        if (!rigid)
            copy._assurance = null;
        copy.History = null;
        copy._historyAt = null;
        copy.FileUnits = [];
        copy._lineage = null;
        copy._path = null;
        return copy;
    }

    /// <summary>Notes, as an object made from nothing (a primitive) is constructed, that everything in it is new.</summary>
    private protected void MadeFromNothing()
    {
        // A primitive of lines, planes, conics and quadrics, or of the poles given, is exact by representation (decision 3430)
        if (ShapeAssurance.IsExactPrimitive(GetType()))
            _assurance = ShapeAssurance.ExactPrimitive().WithGeneralOf(_assurance);
        History = new ModelHistory();
        _historyAt = _shape.Placement;
        _lineage = Lineage.Uniform(new HistoryStep(GetType().Name), _shape);
    }

    /// <summary>
    /// A copy of this object as faces made from curves by the step <paramref name="name"/> (<c>FillOutline</c>,
    /// <c>FindRegions</c>): all of it the step's own, as a primitive's, derived from nothing (decision 2762: a sketch's face
    /// isn't made from its edges in a maker's sense). It keeps no record: what it was given are curves, so
    /// <see cref="Select.New"/> is unanswered as before.
    /// </summary>
    internal ModelShape MadeFromCurves(string name)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy._historyAt = copy._shape.Placement;
        copy._lineage = Lineage.Uniform(new HistoryStep(name), copy._shape);
        copy._path = null;
        return copy;
    }

    /// <summary>
    /// A copy of this object noting the record of how it was made, and the lineage that record gives it: who made each
    /// sub-shape, from what the open <see cref="HistoryLog"/> was given (<see cref="HistoryLog.Bring"/>) and
    /// <paramref name="rule"/>. With no record, all of it is unknown from this step, unless the step consumed all it was
    /// given, when all of it is the step's.
    /// </summary>
    /// <param name="history">The operation's record, or null if it recorded nothing.</param>
    /// <param name="rule">How the operation's inputs are credited.</param>
    /// <param name="name">The operation, for messages: "Join", "Fillet".</param>
    /// <param name="madeFromGone">Input sub-shapes whose own kind the step generated, and whose images are its own though
    /// they are gone from the result: an outward shell's openings (the owner's exception to rule B, decision 2758), and
    /// the corners a 2D fillet or chamfer cuts away, whose new ends are its own (kernel decision 74004).</param>
    /// <param name="trust">How far the record is believed about what had a tag (decision 77002).</param>
    /// <param name="partial">A record the operation keeps from the object, as it leaves some sub-shapes out: tags read it, where
    /// <paramref name="history"/> is null, one by one.</param>
    /// <param name="moved">Where the operation puts a point, where the result is a transformed copy.</param>
    internal ModelShape MadeBy(ModelHistory? history, CreditRule rule, string name, IEnumerable<Shape>? madeFromGone = null,
                               TagTrust trust = TagTrust.Sure, ModelHistory? partial = null, Transform3D? moved = null)
    {
        var copy = WithRecord(history);
        copy._lineage = LineageOf(copy, history, rule, new HistoryStep(name), madeFromGone);
        copy._path = null;
        copy.CarryTags(history ?? partial, name, history is null && partial is not null ? trust | TagTrust.Partial : trust, moved);
        return copy;
    }

    /// <summary>A copy of this object noting the record of how it was made, keeping the lineage it has.</summary>
    internal ModelShape WithRecord(ModelHistory? history)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy.History = history;
        copy._historyAt = copy._shape.Placement;
        return copy;
    }

    /// <summary>
    /// A copy of this object around new geometry made from its own by a later part of the same step (a clean, a
    /// transformation of the geometry): <paramref name="record"/> is what that part did, and the object's record and
    /// lineage are carried through it.
    /// </summary>
    internal ModelShape ThroughStep(Shape result, ModelHistory? history, ModelHistory record, bool copies = false)
    {
        var before = this;
        var copy = Placed(result).WithRecord(history);
        // A transformation (a mirror, a scale, a turn) makes what may be used beside the original: its sub-shapes are copies,
        // each refined by a move's mark; a clean keeps them the same
        copy._lineage = _lineage?.Through(record, before._shape, before.KeyOf, copy._shape, copies && _lineage is { } moved ? CopyPath.Then(_path, Mark.Moved(moved.Ancestors)) : _path);
        copy._path = null;
        // New geometry: its lengths aren't the file's (FileUnits), as Rewrapped's
        copy.FileUnits = [];
        // A transformed copy's tags go by its structure (WithTagsCopiedFrom), so they stay as they are until then
        if (!copies && _tags is { } tags)
            copy._tags = Carried([new(before._shape, tags, true)], copy._shape, record, "Clean", TagTrust.Sure, null);
        return copy;
    }

    /// <summary>The lineage of an object an operation made, from its record and the inputs brought into the open log.</summary>
    private static Lineage LineageOf(ModelShape made, ModelHistory? record, CreditRule rule, HistoryStep step, IEnumerable<Shape>? madeFromGone = null)
    {
        var inputs = HistoryLog.Current?.Inputs ?? [];
        // A copying step's copy (Ops.Mirror's) is what it copies placed again, as a move places it, so each input is read as
        // a moved copy of itself, with a move's mark of its own: one rule for every kind of copy (the owner's image rule, 28
        // November 2026; decision 2759). Its shape is the same, so the record still names its sub-shapes
        if (rule == CreditRule.CopyAll)
            inputs = [.. inputs.Select(i => i.AsMovedCopy())];
        var ancestors = ImmutableArray<HistoryStep>.Empty;
        var gaps = ImmutableArray<HistoryStep>.Empty;
        foreach (var input in inputs)
            if (input._lineage is { } lineage)
            {
                ancestors = CreditSet.Union(ancestors, lineage.Ancestors);
                gaps = CreditSet.Union(gaps, lineage.Gaps);
            }
        // Everything consumed is the step's own, whatever the record says or doesn't. What each sub-shape was derived from
        // is the record's to say (decision 2759): with no record, or nothing given that has a lineage, nothing it made can
        // be told to come from anything asked about, and with a record, from what it names
        if (rule == CreditRule.ConsumeAll && inputs.All(i => i._lineage is null))
            return Lineage.Uniform(step, made._shape, ancestors);
        if (rule == CreditRule.ConsumeAll && record is null)
            return Lineage.Of(step, ancestors, new ModelHistory(), made._shape, _ => null, rule, gaps);
        if (record is null)
            return Lineage.AllUnknown(step, ancestors, gaps, made._shape);
        // A record that doesn't say what became of every part of what the step was given would credit the rest, rebuilt
        // unnamed, to the step: unknown instead, said by FacesMadeBy (the operations that keep what they were given guard
        // their records more closely: KeepsAllOf)
        // Each shape's tracked sub-shapes, explored once for the questions below (decision 3566)
        var tracked = new ModelHistory.TrackedMemo();
        // Where the record starts from all of it and only says that some fates aren't known (an edge an offset can't tell from
        // another), what it names is right all the same: only what it names nowhere, of a kind with one of those, is unknown
        // (kernel decision 74004)
        HashSet<ShapeKind>? unsaidKinds = null;
        if (rule != CreditRule.ConsumeAll && record.Unaccounted(inputs.Select(i => i._shape), made._shape, tracked) is { Count: > 0 } unsaid)
        {
            var started = new HashSet<Shape>(ModelHistory.TrackedSubshapes(record.ExistingInputs.Concat(record.AddedInputs), tracked), ShapeComparer.Same);
            if (!unsaid.All(started.Contains))
                return Lineage.AllUnknown(step, ancestors, gaps, made._shape);
            unsaidKinds = [.. unsaid.Select(s => s.Type)];
        }
        var credits = new Dictionary<Shape, Credit>(ShapeComparer.Same);
        foreach (var input in inputs)
        {
            if (input._lineage is not { } lineage)
                continue;
            // Read once, as the operation works out its own lineage: no index kept for it
            var read = input.KeysReader(keepIndex: false);
            var subs = ModelHistory.TrackedSubshapes([input._shape], tracked);
            var read1 = new Credit[subs.Length];
            // A key two of the input's sub-shapes share: the same object given twice (a move or a split makes keys of their
            // own, decision 2759), so a link to either is marked as not telling which
            HashSet<SubKey>? seen = null, twice = null;
            for (int i = 0; i < subs.Length; i++)
            {
                read1[i] = read(subs[i]);
                foreach (var key in read1[i].Born.IsDefault ? [] : read1[i].Born)
                    if (!(seen ??= []).Add(key))
                        (twice ??= []).Add(key);
            }
            for (int j = 0; j < subs.Length; j++)
            {
                var sub = subs[j];
                var credit = read1[j];
                if (twice is not null && !credit.Born.IsDefault && credit.Born.Any(twice.Contains))
                    credit = credit.AsShared();
                if (!credits.TryGetValue(sub, out var had))
                    credits[sub] = credit;
                else if (rule != CreditRule.ConsumeBrought && !ReferenceEquals(had, credit))
                    // Brought by two inputs (a tool extruded from the target's own face): a join or an intersection doesn't
                    // depend on which operand is which, so it is both's, and shared (ruling 2, then ruling 1)
                    credits[sub] = Credit.Merged([had, credit]);
                // A cut keeps the target's, brought first, as it was there before the tool was made from it
            }
        }
        bool given = inputs.Count > 0 || record.ExistingInputs.Count + record.AddedInputs.Count > 0;
        return Lineage.Of(step, ancestors, record, made._shape, s => credits.TryGetValue(s, out var c) ? c : null, rule, gaps, given,
                          madeFromGone: madeFromGone, tracked: tracked, unsaidKinds: unsaidKinds);
    }

    /// <summary>A sub-shape of this object where its history and lineage recorded it: moved back if the object has moved since.</summary>
    private Shape KeyOf(Shape sub)
    {
        var here = _shape.Placement;
        if (_historyAt is not { } at || TopoUtil.IsSamePlacement(at, here))
            return sub;
        return sub.Moved(at.Multiplied(here.Inverted()));
    }

    /// <summary>A sub-shape where this object's history recorded it, moved to where the object is now.</summary>
    private Shape HereOf(Shape key)
    {
        var here = _shape.Placement;
        if (_historyAt is not { } at || TopoUtil.IsSamePlacement(at, here))
            return key;
        return key.Moved(here.Multiplied(at.Inverted()));
    }

    /// <summary>
    /// This object, already moved into place as one of a pattern's copies (<see cref="AsMovedCopy"/>), as a copy made by
    /// <paramref name="step"/>: its sub-shapes keyed and derived as the move keyed them, so it answers as a moved
    /// copy does, and made by the pattern, remembering what it copies.
    /// </summary>
    internal ModelShape CopiedBy(HistoryStep step)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy._lineage = _lineage is { } lineage ? Lineage.CopyOf(step, lineage, _path) : null;
        // The moves that placed it are the lineage's now (Lineage.CopyOf)
        copy._path = null;
        return copy;
    }

    /// <summary>
    /// This object moved as the caller moves it (<c>Pos * a</c>, <c>Moved</c>, <c>Located</c>), or copied by a pattern or
    /// <c>Ops.Mirror</c>: its sub-shapes refined by a move's mark of its own, so the copy, used beside the original, is told
    /// apart from it, and asked of the original, is its image (decision 2759).
    /// </summary>
    internal ModelShape AsMovedCopy()
    {
        if (_lineage is null)
            return this;
        var copy = (ModelShape)MemberwiseClone();
        // A primitive's, all its own: keyed by a move step of its own, as cheaply as any key; else its keys refined by a path
        if (_path is null && _lineage.MovedAsItsOwn() is { } moved)
            copy._lineage = moved;
        else
            copy._path = CopyPath.Then(_path, Mark.Moved(_lineage.Ancestors));
        return copy;
    }

    /// <summary>What is derived from and what was derived from this object's sub-shapes reads their keys so: refined by its moves.</summary>
    internal Func<Shape, Credit> KeysReader(bool keepIndex = true)
    {
        var read = _lineage!.Reader(withKeys: true, keepIndex);
        var path = _path;
        return path is null ? key => read(KeyOf(key)) : key => read(KeyOf(key)).Refined(path);
    }

    internal ModelShape WithLabelCore(string label)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy.Label = label;
        return copy;
    }

    internal ModelShape WithColorCore(Color? color)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy.Color = color;
        return copy;
    }

    internal ModelShape WithFileUnits(System.Collections.Immutable.ImmutableArray<string> units)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy.FileUnits = units;
        return copy;
    }

    internal ModelShape WithForConstructionCore(bool forConstruction)
    {
        var copy = (ModelShape)MemberwiseClone();
        copy.ForConstruction = forConstruction;
        return copy;
    }

    /// <summary>
    /// <paramref name="target"/> with this object's attributes (label, colour, construction flag) where its own are unset.
    /// The history isn't copied: it says how this object was made, not the target.
    /// </summary>
    internal T CopyAttributesTo<T>(T target) where T : ModelShape
    {
        var copy = (T)target.MemberwiseClone();
        if (copy.Label.Length == 0)
            copy.Label = Label;
        copy.Color ??= Color;
        copy.ForConstruction |= ForConstruction;
        return copy;
    }

    /// <summary>
    /// The record, brought to where the object is now. A relocated object shares the record of the object it was placed
    /// from, which names the sub-shapes where that one was; an operation that extends the record (<c>Clean</c>) needs a
    /// copy chained forward to here.
    /// </summary>
    internal ModelHistory? HistoryHere()
    {
        if (History is null)
            return null;
        var here = _shape.Placement;
        if (_historyAt is not { } at || TopoUtil.IsSamePlacement(at, here))
            return History;
        var recorded = _shape.Located(at);
        return new ModelHistory(History.ExistingInputs, History.AddedInputs)
            .Merge(History)
            .Merge(ModelHistory.FromRelocation(recorded, _shape));
    }

    /// <summary>This object as the algebra's class <typeparamref name="T"/> (a Part, Sketch or Curve): itself if it is one, else that class around its compound, with its attributes and history.</summary>
    internal T As<T>() where T : ModelShape
    {
        if (this is T typed)
            return typed;
        ModelShape wrapped;
        Shape held = this.IsEmpty ? TopoUtil.EmptyCompound() : _shape.IsCompound() ? _shape : TopoUtil.MakeCompound([_shape]);
        wrapped = typeof(T) == typeof(Part) ? new Part(held) : typeof(T) == typeof(Sketch) ? new Sketch(held) : new Curve(held);
        var typedCopy = (T)CopyAttributesTo(wrapped).WithRecord(History);
        typedCopy._lineage = _lineage;
        typedCopy._path = _path;
        // The same object in another class: its warnings are its own still, and its tags, on the same sub-shapes in the
        // compound round them
        typedCopy._warnings = _warnings;
        typedCopy._assurance = _assurance;
        typedCopy._verified = _verified;
        typedCopy._tags = TagsHere is { } tags ? tags.Rerooted(_shape, typedCopy._shape) : _tags;
        return typedCopy;
    }

    /// <summary>This object without an unnecessary compound around one compound: the same class if it can be rebuilt, else a plain one.</summary>
    internal ModelShape Unwrapped()
    {
        if (this.IsEmpty || !_shape.IsCompound() || _shape.ChildCount != 1)
            return this;
        var inner = _shape.ChildShapes()[0];
        if (!inner.IsCompound())
            return this;
        var unwrapped = Placed(inner);
        // The same sub-shapes, so the same tags
        if (TagsHere is { } tags)
            unwrapped._tags = tags.Rerooted(_shape, inner);
        return unwrapped.Unwrapped();
    }

    // ---- Selection ----

    /// <summary>All the vertices in this object.</summary>
    public ShapeList<Vertex> Vertices() => ShapeExtensions.Vertices(this);

    /// <summary>All the non-degenerate edges in this object.</summary>
    public ShapeList<Edge> Edges() => ShapeExtensions.Edges(this);

    /// <summary>All the wires in this object.</summary>
    public virtual ShapeList<Wire> Wires() => ShapeExtensions.Wires(this);

    /// <summary>All the faces in this object.</summary>
    public ShapeList<Face> Faces() => ShapeExtensions.Faces(this);

    /// <summary>All the shells in this object.</summary>
    public ShapeList<Shell> Shells() => ShapeExtensions.Shells(this);

    /// <summary>All the solids in this object.</summary>
    public ShapeList<Solid> Solids() => ShapeExtensions.Solids(this);

    /// <summary>The vertices <paramref name="select"/> picks, by the record of the operation that made this object.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="select"/> is neither <see cref="Select.Last"/> nor
    /// <see cref="Select.New"/> (<c>default(Select)</c>, which selects nothing).</exception>
    /// <returns>
    /// The vertices, none if it made none; or the failure <see cref="ModelingDiagnostics.NoHistory"/> where this object has
    /// no record (<see cref="History"/> is null), so what its operation made is unknown.
    /// </returns>
    public Result<ShapeList<Vertex>> Vertices(Select select) => Failures.Carrying(() => SelectFrom(Vertices(), select));

    /// <summary>The edges <paramref name="select"/> picks (see <see cref="Vertices(Select)"/>).</summary>
    public Result<ShapeList<Edge>> Edges(Select select) => Failures.Carrying(() => SelectFrom(Edges(), select));

    /// <summary>The wires <paramref name="select"/> picks (see <see cref="Vertices(Select)"/>).</summary>
    public virtual Result<ShapeList<Wire>> Wires(Select select) => Failures.Carrying(() => SelectFrom(Wires(), select));

    /// <summary>The faces <paramref name="select"/> picks (see <see cref="Vertices(Select)"/>).</summary>
    public Result<ShapeList<Face>> Faces(Select select) => Failures.Carrying(() => SelectFrom(Faces(), select));

    /// <summary>The shells <paramref name="select"/> picks (see <see cref="Vertices(Select)"/>).</summary>
    public Result<ShapeList<Shell>> Shells(Select select) => Failures.Carrying(() => SelectFrom(Shells(), select));

    /// <summary>The solids <paramref name="select"/> picks (see <see cref="Vertices(Select)"/>).</summary>
    public Result<ShapeList<Solid>> Solids(Select select) => Failures.Carrying(() => SelectFrom(Solids(), select));

    /// <summary>
    /// The object's mass properties as a result (the kernel's <c>Measure</c>, to the precision <c>Volume</c> and <c>Area</c>
    /// use): its volume, centre of mass and moments for a part or an object of solids; its area's for a sketch; its
    /// length's for a curve; or by <paramref name="dimension"/>, if given. A failure, the kernel's
    /// <c>measurement.accuracy-unconfirmed</c> naming the face and why, where a figure couldn't be confirmed to that precision
    /// (decision 2460). <c>Volume</c>, <c>Area</c> and <c>Center()</c> are its shorthands, which throw that failure as a
    /// <see cref="ModelingException"/>.
    /// </summary>
    /// <exception cref="InvalidOperationException">The object is empty: it has nothing to measure.</exception>
    public Result<global::Kerf.Measurement.MassProperties> Measure(global::Kerf.Measurement.Dimension? dimension = null)
    {
        var measured = dimension ?? Dimension switch
        {
            1 => global::Kerf.Measurement.Dimension.Length,
            2 => global::Kerf.Measurement.Dimension.Area,
            _ => global::Kerf.Measurement.Dimension.Volume,
        };
        this.NeedsGeometry("mass properties");
        return global::Kerf.Measurement.MeasureOperations.Measure(_shape, measured, TopoUtil.MeasuredMoments);
    }

    /// <summary>Narrows a list of this object's sub-shapes by what the last operation did.</summary>
    private protected Result<ShapeList<T>> SelectFrom<T>(ShapeList<T> shapes, Select select) where T : IShape
    {
        // default(Select) is no selection: misuse, said before anything else
        if (select is not (Select.Last or Select.New))
            throw new LayerArgumentOutOfRangeException(nameof(select), select, "Select.Last or Select.New; all of an object's faces is Faces().");
        if (History is not { } record)
        {
            // Unknown, not none: a failure, which an empty list would hide (decision 1742; the owner, 24 November 2026)
            return Result<ShapeList<T>>.Failure(Diagnostic.Error(ModelingDiagnostics.NoHistory,
                $"Select.{select} can't be answered: this {GetType().Name} has no record of the operation that made it, so what "
                + "that operation made is unknown. It was given its shape, imported, or made by an operation that records none."));
        }
        // The record names the sub-shapes where the shape was when it was recorded. If the shape has been
        // relocated since, map each sub-shape back there to look it up.
        return select switch
        {
            Select.Last => Result<ShapeList<T>>.Success(shapes.Where(s => record.IsLast(KeyOf(s.AsShape())))),
            Select.New => Result<ShapeList<T>>.Success(shapes.Where(s => record.IsNew(KeyOf(s.AsShape())))),
            _ => throw new LayerArgumentOutOfRangeException(nameof(select)),
        };
    }

    // ---- What a step made ----

    /// <summary>
    /// The faces of this object that <paramref name="step"/>'s operation made: <paramref name="step"/> being the object it
    /// made, this object being it or one made from it through any number of later steps.
    /// </summary>
    /// <remarks>
    /// <para>
    /// A face is credited to the step that made it, not to a Boolean that combined it. A step
    /// makes what it creates from nothing and what it generates from sub-shapes of another kind (a fillet's faces, from
    /// edges); what a later step keeps or rebuilds stays its maker's, trimmed. A join or an intersection makes only what it
    /// truly creates, whichever operand is which; a cut makes what its tool leaves (a pocket's walls and floor), and the
    /// target's faces stay the target's; an extrusion, revolution, loft, sweep or thickening makes everything of its result;
    /// a mirror or a pattern makes its copies (<c>IEnumerable&lt;Placement&gt; * part</c> is a pattern), each remembering what
    /// it copies. A face made from one of its own kind is the step's where the face it was made from is still in the result
    /// (a shell's inner walls, beside the walls it keeps), and stands for that face, staying its maker's, where it is gone (a
    /// solid's offset); edges and vertices alike.
    /// </para>
    /// <para>
    /// A face merged from faces of two steps (a boss flush with a plate's side, joined) is left out and said, as the warning
    /// <see cref="ModelingDiagnostics.MadeByShared"/> carrying them, unless <paramref name="including"/> asks for it
    /// (<see cref="MadeByIncluding.Shared"/>); the faces generated from what the step made and the copies of what it made
    /// are added on request likewise.
    /// </para>
    /// </remarks>
    /// <param name="step">The object the step made, or a copy of it moved or relabelled.</param>
    /// <param name="including">What to add to the faces wholly the step's.</param>
    /// <returns>
    /// The faces, in this object's order, none if none of what the step made is left; or a failure:
    /// <see cref="ModelingDiagnostics.NoHistory"/> where this object or the step has no record;
    /// <see cref="ModelingDiagnostics.MadeByUnknown"/> where the chain from the step to this object passes an operation
    /// that recorded nothing, so some faces might be the step's (it carries those faces);
    /// <see cref="ModelingDiagnostics.NotInHistory"/> where the step isn't one this object is known to have been made through.
    /// </returns>
    public Result<ShapeList<Face>> FacesMadeBy(ModelShape step, MadeByIncluding including = MadeByIncluding.Own) =>
        FacesMadeBy([step], including);

    /// <summary>
    /// The faces of this object made by any of <paramref name="steps"/> (see <see cref="FacesMadeBy(ModelShape, MadeByIncluding)"/>):
    /// for a feature made by several operations, such as an extrusion joined to its target, and a face is shared when it is
    /// partly theirs and partly another step's.
    /// </summary>
    public Result<ShapeList<Face>> FacesMadeBy(IEnumerable<ModelShape> steps, MadeByIncluding including = MadeByIncluding.Own) =>
        Failures.Carrying(() => MadeByCore(Faces(), steps, including, "faces"));

    /// <summary>The edges of this object that <paramref name="step"/> made (see <see cref="FacesMadeBy(ModelShape, MadeByIncluding)"/>).</summary>
    public Result<ShapeList<Edge>> EdgesMadeBy(ModelShape step, MadeByIncluding including = MadeByIncluding.Own) =>
        EdgesMadeBy([step], including);

    /// <summary>The edges of this object made by any of <paramref name="steps"/> (see <see cref="FacesMadeBy(IEnumerable{ModelShape}, MadeByIncluding)"/>).</summary>
    public Result<ShapeList<Edge>> EdgesMadeBy(IEnumerable<ModelShape> steps, MadeByIncluding including = MadeByIncluding.Own) =>
        Failures.Carrying(() => MadeByCore(Edges(), steps, including, "edges"));

    /// <summary>The vertices of this object that <paramref name="step"/> made (see <see cref="FacesMadeBy(ModelShape, MadeByIncluding)"/>).</summary>
    public Result<ShapeList<Vertex>> VerticesMadeBy(ModelShape step, MadeByIncluding including = MadeByIncluding.Own) =>
        VerticesMadeBy([step], including);

    /// <summary>The vertices of this object made by any of <paramref name="steps"/> (see <see cref="FacesMadeBy(IEnumerable{ModelShape}, MadeByIncluding)"/>).</summary>
    public Result<ShapeList<Vertex>> VerticesMadeBy(IEnumerable<ModelShape> steps, MadeByIncluding including = MadeByIncluding.Own) =>
        Failures.Carrying(() => MadeByCore(Vertices(), steps, including, "vertices"));

    /// <summary>
    /// The sub-shapes of <paramref name="maker"/> that <paramref name="subShape"/>, a sub-shape of this object, came from,
    /// where <paramref name="maker"/>'s step made it: an edge's own edge in the object that made it,
    /// through every step since, and so which of its ends is which (trace each of its vertices).
    /// </summary>
    /// <param name="subShape">A vertex, edge or face of this object.</param>
    /// <param name="maker">The object a step before this one made, or a copy of it moved or relabelled: the sub-shapes
    /// returned are where it is.</param>
    /// <returns>
    /// The sub-shapes of <paramref name="maker"/>, one or, where it was merged from several, more; none where
    /// <paramref name="maker"/>'s step didn't make it (a later step did, or another). Or a failure, as
    /// <see cref="FacesMadeBy(ModelShape, MadeByIncluding)"/>'s, and <see cref="ModelingDiagnostics.ForeignSelection"/>
    /// where <paramref name="subShape"/> isn't this object's.
    /// </returns>
    /// <exception cref="ArgumentException"><paramref name="subShape"/> is a solid, shell, wire or compound, which hold
    /// sub-shapes of many makers rather than come from one.</exception>
    public Result<ShapeList<T>> Trace<T>(T subShape, ModelShape maker) where T : struct, IShape<T>
    {
        LayerArgumentNullException.ThrowIfNull(maker);
        if (!subShape.AsShape().IsDefault && subShape.AsShape().Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face))
            throw new LayerArgumentException($"Trace follows a vertex, edge or face, not a {subShape.AsShape().Type}.", nameof(subShape));
        if (Unanswerable(_lineage, [maker], out var asked, out var before) is { } failure)
            return Result<ShapeList<T>>.Failure(failure);
        var lineage = _lineage!;
        var sub = subShape.AsShape();
        if (sub.IsDefault || !TopoUtil.Unique(_shape, sub.Type).Any(s => s.IsSame(sub)))
            return Result<ShapeList<T>>.Failure(Diagnostic.Error(ModelingDiagnostics.ForeignSelection,
                $"The {sub.Type.ToString().ToLowerInvariant()} to trace isn't one of this {GetType().Name}'s.").WithShapes(sub));
        var credit = lineage.CreditOf(KeyOf(sub));
        if (Hidden(credit.Set, asked, before) is { Count: > 0 } hidden)
            return Result<ShapeList<T>>.Failure(Unknown([sub], hidden, "where it came from"));
        if (!AnyAsked(credit.Makers, asked))
            return Result<ShapeList<T>>.Success(new ShapeList<T>([]));
        // The origins are where their makers recorded them; those of this maker's object are its, moved to where it is
        var own = new HashSet<Shape>(TopoUtil.Unique(maker._shape, sub.Type), ShapeComparer.Same);
        var found = credit.Origins.Select(maker.HereOf).Where(own.Contains).Select(s => s.As<T>());
        return Result<ShapeList<T>>.Success(new ShapeList<T>(found, maker));
    }

    // ---- What was derived from what ----

    /// <summary>
    /// The faces of this object derived from <paramref name="parents"/>, sub-shapes of <paramref name="source"/>: an
    /// earlier object, this one made from it through any number of later steps (K-26). A face is derived from what its
    /// operation made it from, as that operation's record says: a fillet's round from the edge it rounded, an extrusion's
    /// side from the profile's edge and its caps from the profile's face, a shell's inner wall from the wall it was offset
    /// from; and from what those were derived from, and so on, unless <paramref name="directly"/> asks for one generation
    /// only.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Derivation is for sub-shapes that are new. One a later step kept, trimmed or split is the same sub-shape, not one
    /// derived from it, so it is never among the answer for itself; and it stays derived from what it was derived from, so
    /// a selection "the face swept from this arc" finds the face however the part was changed since, and however the sketch
    /// was edited, as long as the arc is still there to select (decision 2759).
    /// </para>
    /// <para>
    /// Nothing is guessed from the geometry: where an operation didn't say what it made a face from (a sweep of curves, a
    /// fillet's new corners, a shape taken in with no record), that face is "derivation unrecorded", and the answer fails,
    /// carrying it, wherever it might have been derived from the parents. A copy (a move, <c>part.Mirror(plane)</c>, a
    /// pattern's copy, <c>Ops.Mirror</c>'s) is what it copies placed again, never derived from it, and its sub-shapes are
    /// its own: asked of an object holding the copy, they are the copy's; asked of one made before the copy, they are its
    /// sub-shapes placed again, images of them, so what was made on the copy is found. A piece of a split sub-shape
    /// is part of the whole. A face is derived
    /// from a parent only where that is proved: where a parent asked about might be the one it was made from but isn't
    /// proved to be (it was split after, and the face was made from the whole; or the same object was given twice), the
    /// answer is <see cref="ModelingDiagnostics.DerivationAmbiguous"/>, never one chosen (decision 2759).
    /// </para>
    /// </remarks>
    /// <param name="parents">Vertices, edges or faces of <paramref name="source"/>.</param>
    /// <param name="source">The object the parents are sub-shapes of: the one whose step made them, or one made from it
    /// through steps that kept them, moved or relabelled.</param>
    /// <param name="directly">Only the faces made from the parents by one step, not those made from those in turn.</param>
    /// <returns>
    /// The faces, in this object's order, none if none is derived from the parents; or a failure:
    /// <see cref="ModelingDiagnostics.NoHistory"/> where this object or <paramref name="source"/> has no record;
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> where a parent isn't <paramref name="source"/>'s;
    /// <see cref="ModelingDiagnostics.NotInHistory"/> (or <see cref="ModelingDiagnostics.MadeByUnknown"/>, where a step that
    /// recorded nothing might hide it) where this object isn't known to have been made through <paramref name="source"/>;
    /// <see cref="ModelingDiagnostics.DerivationUnrecorded"/>, carrying the faces, where an operation on the way didn't say
    /// what some faces were made from and they might be derived from the parents.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="parents"/> or <paramref name="source"/> is null.</exception>
    /// <exception cref="ArgumentException">No parents are given, or one is a solid, shell, wire or compound.</exception>
    public Result<ShapeList<Face>> FacesDerivedFrom<T>(IEnumerable<T> parents, ModelShape source, bool directly = false) where T : IShape =>
        Failures.Carrying(() => DerivedFromCore(Faces(), parents, source, directly, "faces"));

    /// <summary>The edges of this object derived from <paramref name="parents"/> (see <see cref="FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>).</summary>
    public Result<ShapeList<Edge>> EdgesDerivedFrom<T>(IEnumerable<T> parents, ModelShape source, bool directly = false) where T : IShape =>
        Failures.Carrying(() => DerivedFromCore(Edges(), parents, source, directly, "edges"));

    /// <summary>The vertices of this object derived from <paramref name="parents"/> (see <see cref="FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>).</summary>
    public Result<ShapeList<Vertex>> VerticesDerivedFrom<T>(IEnumerable<T> parents, ModelShape source, bool directly = false) where T : IShape =>
        Failures.Carrying(() => DerivedFromCore(Vertices(), parents, source, directly, "vertices"));

    /// <summary>
    /// The sub-shapes of <paramref name="source"/> that <paramref name="subShape"/>, a sub-shape of this object, was derived
    /// from by the step that made it (K-26): the edge a fillet's round rounded, the profile edge an extrusion's side came
    /// from, the two faces a Boolean's section edge is where they meet. Traced back through every step since, however the
    /// part has been moved or turned, as <see cref="Trace{T}(T, ModelShape)"/> is.
    /// </summary>
    /// <param name="subShape">A vertex, edge or face of this object.</param>
    /// <param name="source">An object the parents are sub-shapes of: the one the step was given, or one this object was made
    /// through before it (the parents' sub-shapes as they were there, or moved since). The sub-shapes returned are where it
    /// is.</param>
    /// <param name="kind">Only the parents it was derived from so; null for all.</param>
    /// <returns>
    /// The parents found in <paramref name="source"/>, in its order: none where the sub-shape wasn't derived (a primitive's
    /// face, or one a later step only kept or trimmed: the parents are those of the step that made it) or its parents
    /// aren't <paramref name="source"/>'s. Or a failure, as <see cref="FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>'s:
    /// <see cref="ModelingDiagnostics.DerivationUnrecorded"/> where the step that made it didn't say what from and the
    /// parents might be <paramref name="source"/>'s; <see cref="ModelingDiagnostics.ForeignSelection"/> where
    /// <paramref name="subShape"/> isn't this object's.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="subShape"/> is a solid, shell, wire or compound.</exception>
    public Result<ShapeList<Shape>> ParentsOf<T>(T subShape, ModelShape source, DerivationKind? kind = null) where T : struct, IShape<T>
    {
        LayerArgumentNullException.ThrowIfNull(source);
        var sub = subShape.AsShape();
        if (!sub.IsDefault && sub.Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face))
            throw new LayerArgumentException($"ParentsOf follows a vertex, edge or face, not a {sub.Type}.", nameof(subShape));
        if (Unanswerable(_lineage, [source], out _, out _) is { } failure)
            return Result<ShapeList<Shape>>.Failure(failure);
        if (sub.IsDefault || !TopoUtil.Unique(_shape, sub.Type).Any(s => s.IsSame(sub)))
            return Result<ShapeList<Shape>>.Failure(Diagnostic.Error(ModelingDiagnostics.ForeignSelection,
                $"The {sub.Type.ToString().ToLowerInvariant()} to find the parents of isn't one of this {GetType().Name}'s.").WithShapes(sub));
        var credit = KeysReader()(sub);
        var derived = credit.Derived;
        if (derived is null)
            return Result<ShapeList<Shape>>.Success(new ShapeList<Shape>([]));
        if (!derived.IsRecorded)
        {
            // Unrecorded: its parents might be the source's if the source's step came before the one that didn't say
            var sourceSteps = source._lineage!.Ancestors;
            if (sourceSteps.Any(derived.MightHide))
                return Result<ShapeList<Shape>>.Failure(Unrecorded([sub], [derived], $"what this {sub.Type.ToString().ToLowerInvariant()} was derived from"));
            return Result<ShapeList<Shape>>.Success(new ShapeList<Shape>([]));
        }
        var standing = SourceStanding(source);
        var moved = MovesSinceMade(credit);
        var found = new List<Shape>();
        var ambiguous = new List<Shape>();
        foreach (var parent in derived.Parents.Where(p => kind is null || p.Kind == kind))
        {
            // The parent is the source's sub-shape only where it is provably the one (decision 2759, round 5): the only
            // candidate, the same sub-shape or the whole it was a piece of, by a link that didn't name one of two the same, and
            // made from what this sub-shape was made from by the same moves. Otherwise, where any might be it, loud
            // Merged from sub-shapes moved differently, which parent came with which isn't kept: one only where it is so
            // whichever it came with
            var each = moved.Select(m => standing.Candidates(parent, m).DistinctBy(c => c.Sub.Shape, ShapeComparer.Same).ToList()).ToList();
            var candidates = each.SelectMany(c => c).DistinctBy(c => c.Sub.Shape, ShapeComparer.Same).ToList();
            if (candidates.Count == 0)
                continue;
            if (each.All(c => c.Count == 1) && candidates.Count == 1 && candidates[0].Proved && !parent.Shared)
                found.Add(candidates[0].Sub.Shape);
            else
                ambiguous.AddRange(candidates.Select(c => c.Sub.Shape));
        }
        if (ambiguous.Count > 0)
            return Result<ShapeList<Shape>>.Failure(Ambiguous([sub, .. ambiguous],
                $"which of the {ambiguous.Distinct(ShapeComparer.Same).Count()} sub-shapes of the source it might be derived from this {sub.Type.ToString().ToLowerInvariant()} was derived from"));
        var order = ModelHistory.TrackedSubshapes([source._shape]).ToList();
        var distinct = found.Distinct(ShapeComparer.Same).OrderBy(f => order.FindIndex(o => o.IsSame(f))).ToList();
        return Result<ShapeList<Shape>>.Success(new ShapeList<Shape>(distinct, source));
    }

    // The moves a sub-shape was moved by since the step that made it, oldest first, one list for each place it was made at
    // (more than one only where it was merged from sub-shapes of different copies): its parents were moved with it, so the
    // link's parent is the one it named moved so too (decision 2759, round 5)
    private static List<CopyPath?> MovesSinceMade(Credit credit)
    {
        var moves = new List<CopyPath?>();
        if (credit.Born.IsDefaultOrEmpty)
            return [null];
        foreach (var born in credit.Born)
        {
            var only = MovesOf(born.Normal().Path);
            if (!moves.Contains(only))
                moves.Add(only);
        }
        return moves;
    }

    // The moves of a path, oldest first, without its pieces
    private static CopyPath? MovesOf(CopyPath? path)
    {
        CopyPath? result = null;
        foreach (var mark in CopyPath.Marks(path))
            if (!mark.IsPiece)
                result = CopyPath.Then(result, mark);
        return result;
    }

    // A sub-shape of the source as its keys read: the moves and the pieces since the step that made it, apart, as each is
    // compared on its own (decision 2759, round 5)
    private sealed record SourceSub(Shape Shape, Mark[] Moves, Mark[] Pieces);

    // A source's sub-shape that a link's parent might be: Proved, where the parent is it, a piece of it, or it moved on the way
    // from the source; else it might be (a piece of the parent, or the source is moved further than the parent), unproved
    private readonly record struct Candidate(SourceSub Sub, bool Proved);

    private sealed class Standing(Dictionary<(HistoryStep, int), List<SourceSub>> byKey, HistoryStep frame, Mark[] ownMoves)
    {
        public Dictionary<(HistoryStep, int), List<SourceSub>> ByKey { get; } = byKey;

        /// <summary>
        /// The source's sub-shapes the parent a link names might be, the sub-shape derived from it having been moved by
        /// <paramref name="since"/> since it was made (decision 2759, round 6), compared by their paths alone. The parent's
        /// path is the link's with every move since: a move takes the whole object, so a parent still there was moved with
        /// what was derived from it. Moves and pieces are compared apart, the history fixing how they interleave:
        /// <list type="bullet">
        /// <item>Moves: the same; or the source sub-shape's and then more, each a move of an object made through the source
        /// (its newest step among those the move's object was made through), so the parent is the source's own sub-shape moved
        /// on the way from it, an image of it; a move made before the source, or of what didn't come through it, isn't. The
        /// source's sub-shape moved further than the parent: another copy, none; unless by the source's own moves alone, which
        /// leave its lineage its unmoved original's, so it might be asked in the original's stead: unproved. Moves that don't
        /// lead to each other: copies made apart, none.</item>
        /// <item>Pieces: the same, or the parent a piece of the source's sub-shape (part of it): proved. The source's a piece of
        /// the parent, split after the link was made: unproved. Pieces that don't lead to each other are disjoint: none.</item>
        /// </list>
        /// </summary>
        public IEnumerable<Candidate> Candidates(ParentLink link, CopyPath? since)
        {
            var key = link.Key.Normal();
            if (!ByKey.TryGetValue((key.Step, key.Index), out var subs))
                yield break;
            var marks = CopyPath.Marks(key.Path);
            var moves = marks.Where(m => !m.IsPiece).Concat(CopyPath.Marks(since)).ToArray();
            var pieces = marks.Where(m => m.IsPiece).ToArray();
            foreach (var sub in subs)
            {
                bool movesProved;
                if (Leads(sub.Moves, moves))
                {
                    // Moves past the source's that didn't move what came through it: a copy made apart from it, none
                    if (!ImagesOfSource(moves, sub.Moves.Length))
                        continue;
                    movesProved = true;
                }
                else if (Leads(moves, sub.Moves) && ownMoves.Length > 0 && sub.Moves.AsSpan(moves.Length).ToArray().All(ownMoves.Contains))
                    // The source moved further by its own moves alone, its lineage its unmoved original's: which of the two
                    // the object was made through isn't kept
                    movesProved = false;
                else
                    // Moves the parent hasn't: a copy the parent isn't, or moves that don't lead to each other, made apart
                    continue;
                if (Leads(sub.Pieces, pieces))
                    yield return new Candidate(sub, movesProved);
                else if (Leads(pieces, sub.Pieces))
                    yield return new Candidate(sub, Proved: false);
            }
        }

        private bool ImagesOfSource(Mark[] moves, int from)
        {
            for (int i = from; i < moves.Length; i++)
                if (!moves[i].Moves(frame))
                    return false;
            return true;
        }

        // Whether the marks of one lead to the other's: the same, or the same and more after
        private static bool Leads(Mark[] first, Mark[] then) => first.Length <= then.Length && first.AsSpan().SequenceEqual(then.AsSpan(0, first.Length));
    }

    private static Standing SourceStanding(ModelShape source)
    {
        var read = source.KeysReader();
        var byKey = new Dictionary<(HistoryStep, int), List<SourceSub>>();
        foreach (var candidate in ModelHistory.TrackedSubshapes([source._shape]))
        {
            if (candidate.Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face))
                continue;
            var born = read(candidate).Born;
            foreach (var raw in born.IsDefault ? [] : born)
            {
                var key = raw.Normal();
                if (!byKey.TryGetValue((key.Step, key.Index), out var list))
                    byKey[(key.Step, key.Index)] = list = [];
                var marks = CopyPath.Marks(key.Path);
                list.Add(new SourceSub(candidate, [.. marks.Where(m => !m.IsPiece)], [.. marks.Where(m => m.IsPiece)]));
            }
        }
        // The source as a step: the newest it was made through, which every object made from it was made through too
        var frame = source._lineage!.Ancestors.MaxBy(s => s.Serial)!;
        Mark[] own = [.. CopyPath.Marks(source._path).Where(m => !m.IsPiece)];
        return new Standing(byKey, frame, own);
    }

    private static Diagnostic Ambiguous(IEnumerable<Shape> shapes, string what) =>
        Diagnostic.Error(ModelingDiagnostics.DerivationAmbiguous,
            $"Kerf can't say {what}: the history doesn't tell which of the source's sub-shapes it was (a piece of what was split "
            + "after it was used, or one of the same object given twice, or of two copies of it). Ask of the object the step "
            + "that made it was given, or name every piece.").WithShapes(shapes.Distinct(ShapeComparer.Same));

    // Which of the given sub-shapes of this object are derived from the parents, sub-shapes of the source
    private Result<ShapeList<T>> DerivedFromCore<T, TParent>(ShapeList<T> shapes, IEnumerable<TParent> parents, ModelShape source, bool directly, string kind)
        where T : IShape where TParent : IShape
    {
        LayerArgumentNullException.ThrowIfNull(parents);
        LayerArgumentNullException.ThrowIfNull(source);
        var parentList = parents.Select(p => p.AsShape()).ToList();
        if (parentList.Count == 0)
            throw new LayerArgumentException("No parents are given: name the sub-shapes of the source to find what was derived from.", nameof(parents));
        if (parentList.FirstOrDefault(p => !p.IsDefault && p.Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face)) is { IsDefault: false } bad)
            throw new LayerArgumentException($"A parent is a vertex, edge or face, not a {bad.Type}.", nameof(parents));
        if (Unanswerable(_lineage, [source], out _, out _) is { } failure)
            return Result<ShapeList<T>>.Failure(failure);
        if (Failures.Foreign(ModelHistory.TrackedSubshapes([source._shape]), parentList, "sub-shape", "to find what was derived from") is { } foreign)
            return Result<ShapeList<T>>.Failure(foreign.Error);
        var standing = SourceStanding(source);
        var askedShapes = new HashSet<Shape>(parentList, ShapeComparer.Same);
        var bornSteps = standing.ByKey
            .Where(kv => kv.Value.Any(s => askedShapes.Contains(s.Shape)))
            .Select(kv => kv.Key.Item1).Distinct().ToList();
        var read = KeysReader();
        // Each derivation's answer for the moves since, once a query: derived, ambiguous, unknown (an unrecorded one on the
        // way might hide it), or not
        var answers = new Dictionary<(Derivation, CopyPath?[]), Found>(new AnswerComparer());
        var selected = new List<T>();
        var unknown = new List<Shape>();
        var ambiguous = new List<Shape>();
        var hiding = new List<Derivation>();
        foreach (var shape in shapes)
        {
            var credit = read(shape.AsShape());
            if (credit.Derived is not { } derived)
                continue;
            switch (Resolve(derived, [.. MovesSinceMade(credit)], directly))
            {
                case Found.Derived:
                    selected.Add(shape);
                    break;
                case Found.Unknown:
                    unknown.Add(shape.AsShape());
                    break;
                case Found.Ambiguous:
                    ambiguous.Add(shape.AsShape());
                    break;
            }
        }
        if (ambiguous.Count > 0)
            return Result<ShapeList<T>>.Failure(Ambiguous(ambiguous,
                $"whether these {ambiguous.Count} {kind} were derived from what was asked about"));
        if (unknown.Count > 0)
            return Result<ShapeList<T>>.Failure(Unrecorded(unknown, hiding, $"which of these {unknown.Count} {kind} were derived from what was asked about"));
        return Result<ShapeList<T>>.Success(new ShapeList<T>(selected, this));

        // Whether a parent is one asked about, the sub-shape derived from it moved since by those moves (decision 2759,
        // round 5): derived only where provably, every one of the source's sub-shapes it might be being asked about and each
        // the parent or the whole it is a piece of, by a link that didn't name one of two the same. Where one asked about
        // might be it but that isn't proved, ambiguous
        // Merged from sub-shapes moved differently (since holds more than one), which parent came with which isn't kept: derived
        // only where it is so whichever it came with, and none only where none is
        Found Matches(ParentLink parent, CopyPath?[] since)
        {
            var each = since.Select(m => MatchesMoved(parent, m)).Distinct().ToList();
            return each.Count == 1 ? each[0] : Found.Ambiguous;
        }

        Found MatchesMoved(ParentLink parent, CopyPath? since)
        {
            var candidates = standing.Candidates(parent, since).DistinctBy(c => c.Sub.Shape, ShapeComparer.Same).ToList();
            if (!candidates.Any(c => askedShapes.Contains(c.Sub.Shape)))
                return Found.No;
            if (parent.Shared || candidates.Any(c => !c.Proved) || candidates.Any(c => !askedShapes.Contains(c.Sub.Shape)))
                return Found.Ambiguous;
            return Found.Derived;
        }

        Found Resolve(Derivation derived, CopyPath?[] since, bool oneGeneration)
        {
            if (answers.TryGetValue((derived, since), out var known))
                return known;
            // A derivation links only to earlier ones, so this ends; marked first so a shared one is worked out once
            answers[(derived, since)] = Found.No;
            Found answer;
            if (!derived.IsRecorded)
            {
                answer = bornSteps.Any(derived.MightHide) ? Found.Unknown : Found.No;
                if (answer == Found.Unknown)
                    hiding.Add(derived);
            }
            else
            {
                answer = Found.No;
                foreach (var parent in derived.Parents)
                {
                    answer = Better(answer, Matches(parent, since));
                    if (answer == Found.Derived)
                        break;
                }
                // The parent's own parents were moved with it: by its moves when the link was made, then these
                if (answer != Found.Derived && !oneGeneration)
                    foreach (var parent in derived.Parents)
                        if (parent.Up is { } up && Resolve(up, [.. since.Select(m => CopyPath.Joined(MovesOf(parent.Key.Normal().Path), m)).Distinct()], oneGeneration) is var further && further != Found.No)
                        {
                            answer = Better(answer, further);
                            if (answer == Found.Derived)
                                break;
                        }
            }
            answers[(derived, since)] = answer;
            return answer;
        }
    }

    // Derived wins, then a loud answer (ambiguous before unknown), then none
    private static Found Better(Found a, Found b) => (Found)Math.Max((int)a, (int)b);

    // A derivation by identity, with the moves since by their marks
    private sealed class AnswerComparer : IEqualityComparer<(Derivation, CopyPath?[])>
    {
        public bool Equals((Derivation, CopyPath?[]) x, (Derivation, CopyPath?[]) y) =>
            ReferenceEquals(x.Item1, y.Item1) && x.Item2.AsSpan().SequenceEqual(y.Item2);

        public int GetHashCode((Derivation, CopyPath?[]) x)
        {
            var hash = new HashCode();
            hash.Add(System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(x.Item1));
            foreach (var m in x.Item2)
                hash.Add(m);
            return hash.ToHashCode();
        }
    }

    // In order of precedence, the greatest winning: none, unknown, ambiguous, derived
    private enum Found
    {
        No,
        Unknown,
        Ambiguous,
        Derived,
    }

    private static Diagnostic Unrecorded(IEnumerable<Shape> shapes, IEnumerable<Derivation> at, string what)
    {
        var steps = at.Select(d => d.UnrecordedAt).OfType<HistoryStep>().Distinct().ToList();
        bool given = at.Any(d => d.UnknownInput);
        var names = steps.Select(s => s.Name).ToList();
        var where = names.Count == 1 ? $"a {names[0]}" : $"{names.Count} steps ({string.Join(", ", names)})";
        return Diagnostic.Error(ModelingDiagnostics.DerivationUnrecorded,
            $"Kerf can't say {what}: on the way to this object, {where} didn't say what it made some sub-shapes from"
            + (given ? ", or was given a shape with no record of how it was made" : "") + ", so they might be derived from them.").WithShapes(shapes);
    }

    // What any of the steps made, of the given sub-shapes of this object, by the rulings in FacesMadeBy's remarks
    private Result<ShapeList<T>> MadeByCore<T>(ShapeList<T> shapes, IEnumerable<ModelShape> steps, MadeByIncluding including, string kind)
        where T : IShape
    {
        LayerArgumentNullException.ThrowIfNull(steps);
        var stepList = steps.ToList();
        if (stepList.Count == 0)
            throw new LayerArgumentException("No step is given: name the object the step made.", nameof(steps));
        if (stepList.Any(s => s is null))
            throw new LayerArgumentNullException(nameof(steps), "A step is null.");
        if (Unanswerable(_lineage, stepList, out var asked, out var before) is { } failure)
            return Result<ShapeList<T>>.Failure(failure);
        var read = _lineage!.SetReader();
        var selected = new List<T>();
        var shared = new List<Shape>();
        var unknown = new List<Shape>();
        var unknownAt = new List<HistoryStep>();
        foreach (var shape in shapes)
        {
            var credit = read(KeyOf(shape.AsShape()));
            // Most sub-shapes' makers are known: the lists of what hides them are made only for those that aren't
            if (!credit.IsKnown || (including.HasFlag(MadeByIncluding.Copies) && !credit.CopyOfUnknownAt.IsEmpty))
            {
                var hidden = Hidden(credit, asked, before);
                // A copy of something whose maker is unknown: whether it copies what the steps made is unknown, if that's asked
                if (including.HasFlag(MadeByIncluding.Copies))
                    hidden.AddRange(credit.CopyOfUnknownAt.Where(at => !before.Contains(at) || asked.Contains(at)));
                if (hidden.Count > 0)
                {
                    unknown.Add(shape.AsShape());
                    unknownAt.AddRange(hidden);
                    continue;
                }
            }
            bool theirs = AnyAsked(credit.Makers, asked);
            bool wholly = theirs && credit.IsKnown && AllAsked(credit.Makers, asked);
            bool include = wholly
                || (theirs && including.HasFlag(MadeByIncluding.Shared))
                || (including.HasFlag(MadeByIncluding.Generated) && AnyAsked(credit.GeneratedFrom, asked))
                || (including.HasFlag(MadeByIncluding.Copies) && AnyAsked(credit.CopyOf, asked));
            if (include)
                selected.Add(shape);
            else if (theirs)
                shared.Add(shape.AsShape());
        }
        if (unknown.Count > 0)
            return Result<ShapeList<T>>.Failure(Unknown(unknown, unknownAt, $"which of these {unknown.Count} {kind} it made"));
        ImmutableArray<Diagnostic> warnings = shared.Count == 0 ? [] :
        [
            Diagnostic.Warning(ModelingDiagnostics.MadeByShared,
                $"{shared.Count} {(shared.Count == 1 ? kind.TrimEnd('s').Replace("vertice", "vertex", StringComparison.Ordinal) + " is" : kind + " are")} partly "
                + "made by the step asked about and partly by another, so left out; MadeByIncluding.Shared includes them.").WithShapes(shared),
        ];
        return Result<ShapeList<T>>.Success(new ShapeList<T>(selected, this), warnings);
    }

    // Loops rather than LINQ over a method group: asked of every sub-shape, they would make a delegate and an enumerator each
    private static bool AnyAsked(ImmutableArray<HistoryStep> steps, HashSet<HistoryStep> asked)
    {
        foreach (var step in steps)
            if (asked.Contains(step))
                return true;
        return false;
    }

    private static bool AllAsked(ImmutableArray<HistoryStep> steps, HashSet<HistoryStep> asked)
    {
        foreach (var step in steps)
            if (!asked.Contains(step))
                return false;
        return true;
    }

    // The steps where what made a credited sub-shape became unknown and might have hidden the asked steps' making it. One
    // that took in a shape with no record hides only what came before it: the asked steps, if they came before it (it isn't
    // among the steps they were made through). One that recorded nothing hides its own making too: the asked steps, if
    // they came before it or are it
    private static List<HistoryStep> Hidden(CreditSet credit, HashSet<HistoryStep> asked, StepsBefore before)
    {
        var hidden = new List<HistoryStep>();
        foreach (var at in credit.UnknownAt)
            if (!before.Contains(at))
                hidden.Add(at);
        foreach (var at in credit.UnrecordedAt)
            if (!before.Contains(at) || asked.Contains(at))
                hidden.Add(at);
        return hidden;
    }

    // Why "made by" can't be asked of this object about these steps, if it can't: either has no lineage, or the steps aren't
    // among what it was made through (unknown if a gap hides them). The steps asked and every step they were made through
    private static Diagnostic? Unanswerable(Lineage? lineage, IReadOnlyList<ModelShape> steps, out HashSet<HistoryStep> asked,
                                             out StepsBefore before)
    {
        asked = [];
        var ancestors = new List<ImmutableArray<HistoryStep>>(steps.Count);
        before = new StepsBefore(ancestors);
        foreach (var step in steps)
        {
            if (step._lineage is not { } made)
                return Diagnostic.Error(ModelingDiagnostics.NoHistory,
                    $"What the {step.GetType().Name} asked about made can't be told: it has no record of the operation that made it "
                    + "(it was given its shape, imported, or made by an operation that records none), so it can't be told apart as a step.");
            asked.Add(made.Step);
            ancestors.Add(made.Ancestors);
        }
        if (lineage is null)
            return Diagnostic.Error(ModelingDiagnostics.NoHistory,
                "What an earlier step made can't be told of this object: it has no record of the operation that made it (it was "
                + "given its shape, imported, or made by an operation that records none).");
        if (!AnyAsked(lineage.Ancestors, asked))
        {
            var known = before;
            var hiding = lineage.Gaps.Where(g => !known.Contains(g)).ToList();
            return hiding.Count > 0
                ? Unknown([], hiding, "whether this object was made from it")
                : Diagnostic.Error(ModelingDiagnostics.NotInHistory,
                    "The step asked about isn't one this object is known to have been made through: ask of the object made from it.");
        }
        return null;
    }

    // The steps the asked steps were made through, as a set made only when first asked of: most queries never ask, as only
    // a sub-shape whose maker is unknown does, and a long chain's ancestors would be a set of hundreds made every query
    private sealed class StepsBefore(List<ImmutableArray<HistoryStep>> ancestors)
    {
        private HashSet<HistoryStep>? _set;

        public bool Contains(HistoryStep step)
        {
            if (_set is null)
            {
                _set = [];
                foreach (var steps in ancestors)
                    _set.UnionWith(steps);
            }
            return _set.Contains(step);
        }
    }

    private static Diagnostic Unknown(IEnumerable<Shape> shapes, IEnumerable<HistoryStep> at, string what)
    {
        var names = at.Distinct().Select(s => s.Name).ToList();
        var where = names.Count == 1 ? $"a {names[0]}" : $"{names.Count} steps ({string.Join(", ", names)})";
        return Diagnostic.Error(ModelingDiagnostics.MadeByUnknown,
            $"Kerf can't say {what}: on the way to this object, {where} recorded nothing of what became of what it was given, or "
            + "was given a shape with no record of how it was made, so what came before it is unknown.").WithShapes(shapes);
    }

    // ---- Equality ----

    /// <summary>
    /// Whether two objects are the same, as the kernel's <c>Shape ==</c>: they hold the same data at the same place in the
    /// same orientation (<c>IsSameAndOriented</c>; decision 3118). A reversed copy isn't equal; <c>IsSame</c> asks without
    /// the orientation. Empty objects of one class are all the same nothing. Label, colour and warnings aren't compared.
    /// </summary>
    public bool Equals(ModelShape? other)
    {
        if (other is null)
            return false;
        bool empty = this.IsEmpty, otherEmpty = other.IsEmpty;
        if (empty || otherEmpty)
            return empty && otherEmpty && GetType() == other.GetType();
        return _shape.IsSameAndOriented(other._shape);
    }

    /// <inheritdoc/>
    public override bool Equals(object? obj) => obj is ModelShape s && Equals(s);

    /// <summary>A hash consistent with <see cref="Equals(ModelShape?)"/>: it leaves the orientation out, so it suits <c>IsSame</c> too.</summary>
    public override int GetHashCode() => this.IsEmpty ? GetType().GetHashCode() : ShapeComparer.Same.GetHashCode(_shape);

    /// <summary>Whether two objects are the same, in the same orientation (see <see cref="Equals(ModelShape?)"/>).</summary>
    public static bool operator ==(ModelShape? a, ModelShape? b) => a is null ? b is null : a.Equals(b);

    /// <summary>Whether two objects aren't the same, or are in opposite orientations.</summary>
    public static bool operator !=(ModelShape? a, ModelShape? b) => !(a == b);

    /// <summary>The class name, label and placement, for debugging.</summary>
    public override string ToString() =>
        $"{GetType().Name}" + (Label.Length > 0 ? $", label({Label})" : "") + (this.IsEmpty ? "()" : $" at {this.Placement}");
}

/// <summary>A compound of 1D shapes: edges and wires. The curve objects (<see cref="Line"/>, <see cref="Polyline"/>…) hold one edge or wire.</summary>
public partial class Curve : ModelShape, IShape1D
{
    /// <summary>The empty Curve.</summary>
    public Curve() : base((Shape?)null) { }

    /// <summary>A curve of the given edges and wires.</summary>
    public Curve(IEnumerable<Shape> shapes, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(shapes), label, color) => Around(shapes);

    /// <summary>A curve of the given edges.</summary>
    public Curve(IEnumerable<Edge> edges, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(edges.Select(e => (Shape)e)), label, color) => Around(edges);

    /// <summary>A curve of the given wires.</summary>
    public Curve(IEnumerable<Wire> wires, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(wires.Select(w => (Shape)w)), label, color) => Around(wires);

    /// <summary>A curve holding a kernel shape: a compound, edge or wire.</summary>
    public Curve(Shape shape, string label = "", Color? color = null) : base(shape, label, color) { }

    // A curve made as its constructor's step (an object's: what making it warns is the object's)
    private protected Curve(Func<Shape> build) : base(build) { }

    internal override int? Dimension => 1;

    internal override ModelShape MakeZero() => new Curve();

    /// <summary>The wires made from the curve's edges.</summary>
    public override ShapeList<Wire> Wires() => Shape.Type == ShapeKind.Wire ? base.Wires() : OneD.EdgesToWires(Edges().Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);

    /// <summary>The wires made from the edges <paramref name="select"/> picks.</summary>
    public override Result<ShapeList<Wire>> Wires(Select select) =>
        Failures.Carrying(() => Edges(select).Map(edges => OneD.EdgesToWires(edges.Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9)));

    private Wire AsWire() => Shape.TryAs(out Wire wire) && !Shape.IsDefault ? wire : WireExtensions.MakeWireOrEmpty(Edges());

    /// <summary>The point at a parameter along the curve, which must be continuous.</summary>
    public Point3D PositionAt(double position) => Shape.TryAs(out Edge edge) && !Shape.IsDefault ? edge.PositionAt(position) : AsWire().PositionAt(position);

    /// <summary>The tangent at a parameter along the curve, which must be continuous.</summary>
    public Vector3D TangentAt(double position) => Shape.TryAs(out Edge edge) && !Shape.IsDefault ? edge.TangentAt(position) : AsWire().TangentAt(position);

    /// <summary>The placement at a parameter along the curve, which must be continuous.</summary>
    public Placement PlacementAt(double position) => Shape.TryAs(out Edge edge) && !Shape.IsDefault ? edge.PlacementAt(position) : AsWire().PlacementAt(position);
}

/// <summary>A compound of 2D shapes: faces.</summary>
public partial class Sketch : ModelShape
{
    /// <summary>The empty Sketch.</summary>
    public Sketch() : base((Shape?)null) { }

    /// <summary>A sketch of the given shapes.</summary>
    public Sketch(IEnumerable<Shape> shapes, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(shapes), label, color) => Around(shapes);

    /// <summary>A sketch of the given faces.</summary>
    public Sketch(IEnumerable<Face> faces, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(faces.Select(f => (Shape)f)), label, color) => Around(faces);

    /// <summary>A sketch holding a kernel shape.</summary>
    public Sketch(Shape shape, string label = "", Color? color = null) : base(shape, label, color) { }

    // A sketch made as its constructor's step (an object's: what making it warns is the object's)
    private protected Sketch(Func<Shape> build) : base(build) { }

    internal override int? Dimension => 2;

    internal override ModelShape MakeZero() => new Sketch();
}

/// <summary>A compound of 3D shapes: solids.</summary>
public partial class Part : ModelShape
{
    /// <summary>The empty Part.</summary>
    public Part() : base((Shape?)null) { }

    /// <summary>A part of the given shapes.</summary>
    public Part(IEnumerable<Shape> shapes, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(shapes), label, color) => Around(shapes);

    /// <summary>A part of the given solids.</summary>
    public Part(IEnumerable<Solid> solids, string label = "", Color? color = null) : base(TopoUtil.MakeCompoundOf(solids.Select(s => (Shape)s)), label, color) => Around(solids);

    /// <summary>A part holding a kernel shape.</summary>
    public Part(Shape shape, string label = "", Color? color = null) : base(shape, label, color) { }

    // A part made as its constructor's step (an object's: what making it warns is the object's)
    private protected Part(Func<Shape> build) : base(build) { }

    internal override int? Dimension => 3;

    internal override ModelShape MakeZero() => new Part();

    /// <summary>
    /// The most a fillet's radius on <paramref name="edges"/> can be, from their geometry, without trying (the kernel's
    /// <c>FilletRadiusBound</c>, on the part's shape): no fillet above it fits on the faces beside the edges (a larger one is
    /// refused, or built past a face's end with the warning <c>fillet.past-face-end</c>), and other things can stop one sooner. Null
    /// if the edges say nothing. <see cref="Shape3DExtensions.FindMaximumFilletRadius"/> finds the largest that builds. Both are
    /// for the default options: <see cref="ModelFilletOptions.TightCorners"/> builds past a corner's radius.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentException">No edges are given.</exception>
    /// <exception cref="InvalidOperationException">The part is empty.</exception>
    /// <exception cref="ModelingException">An edge isn't the part's own (<see cref="ModelingDiagnostics.ForeignSelection"/>,
    /// as <c>Fillet</c> fails), carrying it.</exception>
    public global::Kerf.Fillets.SizeBound? FilletRadiusBound(IEnumerable<Edge> edges) =>
        global::Kerf.Fillets.FilletOperations.FilletRadiusBound(Shape, OwnEdges(edges, "to fillet")).ValueOrFailure();

    // The edges, checked as Fillet checks them: another copy's are the selection's failure, not the kernel's argument error
    private List<Edge> OwnEdges(IEnumerable<Edge> edges, string purpose)
    {
        LayerArgumentNullException.ThrowIfNull(edges);
        this.NeedsGeometry("edges");
        var list = edges.ToList();
        if (list.Count == 0)
            throw new LayerArgumentException("No edges are given.", nameof(edges));
        if (Failures.Foreign(Edges().Select(e => (Shape)e), list, "edge", purpose) is { } foreign)
            throw foreign;
        return list;
    }

    /// <summary>
    /// The most one chamfer length on both faces of <paramref name="edges"/> can be, from their geometry, without trying (the
    /// kernel's <c>ChamferDistanceBound</c>, on the part's shape). No chamfer longer than this fits on the faces beside the edges: a
    /// longer one is refused, or built past a face's end with the warning <c>fillet.past-face-end</c>. It is an upper bound, not a
    /// length known to build: other things can stop a shorter one, and an edge or face that isn't judged sets no bound. Null if the
    /// edges say nothing. <see cref="Shape3DExtensions.FindMaximumChamferDistance"/> finds a length that builds.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentException">No edges are given.</exception>
    /// <exception cref="InvalidOperationException">The part is empty.</exception>
    /// <exception cref="ModelingException">An edge isn't the part's own (<see cref="ModelingDiagnostics.ForeignSelection"/>),
    /// carrying it.</exception>
    public global::Kerf.Fillets.SizeBound? ChamferDistanceBound(IEnumerable<Edge> edges) =>
        global::Kerf.Fillets.FilletOperations.ChamferDistanceBound(Shape, OwnEdges(edges, "to chamfer")).ValueOrFailure();
}

/// <summary>
/// An immutable tree of objects whose kernel compound is built from its children, each placed relative to the assembly. It
/// has a label and colour of its own. A leaf is an assembly with no children holding a shape of any kind.
/// </summary>
/// <remarks>
/// Unlike build123d's, a child holds no reference to its parent: an assembly is navigated from its root, and a node's
/// global placement is that of the path to it from the root it is reached through.
/// </remarks>
public class Assembly : ModelShape
{
    /// <summary>An assembly of children, placed relative to it.</summary>
    public Assembly(IEnumerable<ModelShape> children, string label = "", Color? color = null) : this(children.ToList(), label, color) { }

    private Assembly(List<ModelShape> children, string label, Color? color)
        : base(TopoUtil.MakeCompoundOf(children.Select(c => c.Shape)), label, color)
    {
        Children = children;
        AroundObjects(children);
        // Its own tags only; its children's are asked of them (decision 3402)
        TagsAsBuilt(children);
    }

    /// <summary>An assembly with no children around a kernel shape: an assembly's node of any kind of shape.</summary>
    public Assembly(Shape shape, string label = "", Color? color = null) : base(shape, label, color) => Children = [];

    /// <summary>The children: empty for a leaf.</summary>
    public IReadOnlyList<ModelShape> Children { get; private set; }

    internal override ModelShape MakeZero() => new Assembly(TopoUtil.EmptyCompound());

    /// <summary>A copy of this assembly with other children, rebuilt from them at this assembly's placement.</summary>
    /// <remarks>An assembly of wires alone can have a placement that mirrors. Given a child with faces, which can't be placed
    /// so (kernel decision 3659), its copy has the children mirrored, each at its place, and no placement of its own.</remarks>
    public Assembly WithChildren(IEnumerable<ModelShape> children)
    {
        var list = children.ToList();
        var at = Shape.Placement;
        if (at.Transform.IsNegative && list.Any(c => !c.IsEmpty && !c.Shape.AllFaces().IsEmpty))
        {
            list = [.. list.Select(c => c.IsEmpty ? c : c.Moved(at))];
            at = Placement.Identity;
        }
        var rebuilt = TopoUtil.MakeCompound(list.Select(c => c.Shape)).Located(at);
        var copy = (Assembly)Rewrapped(rebuilt);
        copy.Children = list;
        copy.AroundObjects(list);
        copy.TagsAsBuilt(list);
        return copy;
    }

    /// <summary>The immediate elements of this assembly in global coordinates, taking it as the root.</summary>
    internal List<Shape> GlobalElements()
    {
        if (Children.Count == 0)
            return Shape.ChildShapes();
        Placement placement = this.Placement;
        return [.. Children.Select(c => ((Shape)c).Moved(placement))];
    }

    /// <summary>The parts of this assembly in pre-order: the nodes with their own geometry, each at its global placement.</summary>
    internal List<(ModelShape Part, Shape Placed)> Parts()
    {
        var parts = new List<(ModelShape, Shape)>();
        void Walk(ModelShape node, Placement global)
        {
            if (node is Assembly { Children.Count: > 0 } assembly)
                foreach (var child in assembly.Children)
                    VisitChild(child, global);
        }
        void VisitChild(ModelShape child, Placement parentGlobal)
        {
            var global = parentGlobal * child.Placement;
            if (child is not Assembly { Children.Count: > 0 })
                parts.Add((child, child.Shape.Located(global)));
            Walk(child, global);
        }
        Walk(this, this.IsEmpty ? Placement.Identity : this.Placement);
        return parts;
    }

    /// <summary>
    /// Whether any parts of this assembly overlap: each pair, at their global placements, is checked for a common volume
    /// greater than <paramref name="tolerance"/> (mm³; null, the default, for 1e-5 or the query rule's for the pair's
    /// smaller volume if that is more, decision 3706: 1e-9 of it, more than 1e-5 past 1e4 mm³). Returns the first such
    /// pair and the volume they share, with what was warned of on the way (<see cref="IntersectingChildren.Warnings"/>).
    /// </summary>
    /// <remarks>
    /// Until 0.14 a pair whose check warned (a loose input, a common made again) threw the warning as a failure, so an
    /// assembly holding one such pair got no answer (decision 84505). A check that fails still throws.
    /// </remarks>
    /// <exception cref="ModelingException">A pair's common couldn't be found.</exception>
    public IntersectingChildren FindIntersectingChildren(bool includeParent = false, double? tolerance = null)
    {
        var (found, warnings) = Failures.Answered(() => FirstIntersecting(includeParent, tolerance));
        return found with { Warnings = warnings };
    }

    private IntersectingChildren FirstIntersecting(bool includeParent, double? tolerance)
    {
        var parts = Parts();
        var children = parts.Select(p => p.Part).ToList();
        var placed = parts.Select(p => p.Placed).ToList();
        if (includeParent)
        {
            children.Insert(0, this);
            placed.Insert(0, placed.Count > 0 ? TopoUtil.MakeCompoundOf(placed) : this);
        }
        // Each child's box as a solid, located at its corner (before D3, the public Solid.FromBoundingBox)
        var boxes = placed.Select(p => p.BoxWithWarnings())
                          .Select(box => ShapeBuilders.BoxSolid(box.Size.X, box.Size.Y, box.Size.Z).Located(Placement.At(box.Minimum))).ToList();
        for (int i = 0; i < children.Count; i++)
            for (int j = i + 1; j < children.Count; j++)
            {
                var (a, b) = (i, j);
                var (volume, threshold) = Failures.Naming(() => PairNamed(children, a, b, includeParent), () =>
                {
                    // Bounding boxes first, then the shapes themselves, which may be complex
                    if (boxes[a].Intersect(boxes[b].AsShape()).Count == 0)
                        return (0.0, 0.0);
                    var common = placed[a].Intersect(placed[b]);
                    return common.Count == 0
                        ? (0.0, 0.0)
                        : (common.Solids().Sum(s => s.Volume),
                           tolerance ?? Math.Max(1e-5, ToleranceSizes.Query(Math.Min(placed[a].Solids().Sum(x => x.Volume), placed[b].Solids().Sum(x => x.Volume)))));
                });
                if (volume > threshold)
                    return new(true, (children[i], children[j]), volume);
            }
        return new(false, (null, null), 0.0);
    }

    // The pair a warning is about, by its parts' labels and their places among the parts, depth first; the assembly itself,
    // where it is checked too, comes before them
    private static string PairNamed(List<ModelShape> parts, int i, int j, bool parentFirst)
    {
        int before = parentFirst ? 1 : 0;
        string Named(int k) => k < before ? "the assembly" : $"part {k + 1 - before} of {parts.Count - before}{(parts[k].Label.Length > 0 ? $" ('{parts[k].Label}')" : "")}";
        return $"Checking {Named(i)} against {Named(j)}";
    }

    /// <inheritdoc/>
    public override string ToString() =>
        $"{GetType().Name}" + (Label.Length > 0 ? $", label({Label})" : "") + $", #children({Children.Count})";
}

/// <summary>
/// What <see cref="Assembly.FindIntersectingChildren"/> found: the first pair of parts that overlap, if any do, and what was
/// warned of while the pairs were checked.
/// </summary>
/// <param name="Intersect">Whether two parts overlap.</param>
/// <param name="Shapes">The first pair that does; both null where none does.</param>
/// <param name="Volume">The volume that pair shares, mm³; 0 where none does.</param>
public sealed record IntersectingChildren(bool Intersect, (ModelShape? A, ModelShape? B) Shapes, double Volume)
{
    /// <summary>
    /// What the checks of the pairs warned of, in the order first raised, each once: every pair's as far as they were
    /// checked, up to the first that overlaps, naming the pair by its parts' places in the assembly and labels. Empty where
    /// nothing was. Look at it where the answer matters: until 0.14 such a warning was thrown, and a deconstruction or the
    /// conversion to a tuple leaves it behind.
    /// </summary>
    public ImmutableArray<Diagnostic> Warnings { get; init; } = [];

    /// <summary>The answer alone, as the tuple returned until 0.14, without <see cref="Warnings"/>.</summary>
    public static implicit operator (bool Intersect, (ModelShape? A, ModelShape? B) Shapes, double Volume)(IntersectingChildren found)
    {
        LayerArgumentNullException.ThrowIfNull(found);
        return (found.Intersect, found.Shapes, found.Volume);
    }
}
