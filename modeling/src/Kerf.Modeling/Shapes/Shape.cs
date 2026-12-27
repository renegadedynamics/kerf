namespace Kerf.Modeling;

/// <summary>
/// build123d's conveniences on the kernel's shapes: extension members on <see cref="Shape"/>, <see cref="Vertex"/>,
/// <see cref="Edge"/>, <see cref="Wire"/>, <see cref="Face"/>, <see cref="Shell"/>, <see cref="Solid"/> and
/// <see cref="Compound"/>, and on the objects that hold one (<see cref="ModelShape"/>).
/// </summary>
/// <remarks>
/// <para>
/// A shape is immutable, and every operation returns a new one. A <see cref="ModelShape"/> keeps its class:
/// <c>box.Moved(loc)</c> is a <c>Box</c>, and a typed shape keeps its type: <c>edge.Moved(loc)</c> is an
/// <see cref="Edge"/>.
/// </para>
/// <para>
/// The zero of a type is its default value, <c>default(Solid)</c>: it <see cref="get_IsEmpty">is empty</see>, has no
/// sub-shapes, and adding it to another shape leaves that shape unchanged. An empty compound is empty too.
/// </para>
/// </remarks>
public static partial class ShapeExtensions
{
    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        /// <summary>True for the zero of a shape type: a shape with nothing in it.</summary>
        public bool IsEmpty => TopoUtil.IsNothing(self.AsShape());

        /// <summary>Raises the one error for asking an empty shape for a place or direction, which it hasn't got.</summary>
        internal void NeedsGeometry(string askedFor)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException($"An empty {typeof(TSelf).Name} has no {askedFor}");
        }

        /// <summary>The dimension of the shape (0 to 3), or null for a compound of mixed or no dimension.</summary>
        internal int? Dim => self is ModelShape model ? model.Dimension : self.AsShape().IsDefault ? DimOfType(self.GetType()) : TopoUtil.Dim(self.AsShape());

        /// <summary>The rank of the type in a boolean's result: Vertex 0 … Solid 3, Compound 4.</summary>
        internal double Order => OrderOf(self.AsShape());

        /// <summary>
        /// Whether two shapes are the same: the same data at the same place, either orientation. Two empty shapes are the same
        /// nothing. The place is the same placement datum, an identity Kerf keeps internal, not two placements equal by value
        /// (<c>Placement.Equals</c>). <c>==</c> on objects, as on kernel shapes, also asks for the same orientation
        /// (<c>IsSameAndOriented</c>; decision 3118).
        /// </summary>
        public bool IsSame<TOther>(TOther other) where TOther : IShape
        {
            Shape a = self.AsShape(), b = other.AsShape();
            bool emptyA = TopoUtil.IsNothing(a), emptyB = TopoUtil.IsNothing(b);
            return emptyA || emptyB ? emptyA && emptyB : a.IsSame(b);
        }

        /// <summary>The kind of shape and its place, for debugging and messages: <c>Solid at Placement(…)</c>, and for a vertex <c>Vertex(1, 2, 3)</c>.</summary>
        public string Describe() => ShapeExtensions.DescribeOf(self.AsShape(), typeof(TSelf));
    }

    extension<TSelf>(TSelf self) where TSelf : struct, IShape<TSelf>
    {
        /// <summary>The kind of shape. An empty shape reports its own type's kind.</summary>
        public ShapeKind ShapeType => self.AsShape().IsDefault || TopoUtil.IsNothing(self.AsShape()) ? TSelf.Type : self.AsShape().Type;
    }

    /// <summary>The rank of a shape's type in a boolean's result.</summary>
    internal static double OrderOf(Shape shape)
    {
        if (shape.IsDefault)
            return 4.0;
        return shape.Type switch
        {
            ShapeKind.Vertex => 0.0,
            ShapeKind.Edge => 1.0,
            ShapeKind.Wire => 1.5,
            ShapeKind.Face => 2.0,
            ShapeKind.Shell => 2.5,
            ShapeKind.Solid => 3.0,
            _ => 4.0,
        };
    }

    internal static string DescribeOf(Shape shape, Type type)
    {
        var name = shape.IsDefault || TopoUtil.IsNothing(shape) ? (type == typeof(Shape) ? "Shape" : type.Name) : shape.Type.ToString();
        if (TopoUtil.IsNothing(shape))
            return $"{name}()";
        if (shape.IsVertex() && shape.TryAs(out Vertex vertex))
            return $"Vertex{Formatting.Point(vertex.Point, Formatting.Number)}";
        return $"{name} at {Kerf.Construction.LocalFrame.InWorld(shape.Placement)}";
    }

    /// <summary>
    /// The shape equivalent of what <c>Intersect</c> was given: a shape itself, a vertex at a point or a placement's position,
    /// an edge along an axis, or a face on a plane (before D3 the public <c>ShapeOf</c>, decision 3039).
    /// </summary>
    /// <exception cref="LayerFaultException">It has no shape equivalent, which no caller can give (decision 3375).</exception>
    internal static Shape ShapeOfAny(object obj) => obj switch
    {
        IShape s => s.AsShape(),
        Point3D v => Kerf.Construction.ShapeFactory.VertexAt(v),
        Placement l => Kerf.Construction.ShapeFactory.VertexAt(l.Origin),
        Axis3D a => ShapeBuilders.AxisEdge(a),
        Frame3D p => ShapeExtensions.MakePlaneFace(p),
        _ => throw new LayerFaultException($"{obj?.GetType().Name ?? "null"} has no shape equivalent: a CurveExtent holds only a shape, point, placement, plane or axis, and a default one is refused before this."),
    };

    /// <summary>A compound of the shapes, keeping the record they share.</summary>
    internal static Shape MakeComposite(IEnumerable<Shape> shapes)
    {
        var list = shapes.ToList();
        var composite = TopoUtil.MakeCompound(list.Where(s => !TopoUtil.IsNothing(s)));
        // Pieces of one operation share its record; wrapping them keeps it
        var records = list.Select(s => s.History).OfType<ModelHistory>().Distinct().ToList();
        return records.Count == 1 ? ((Shape)composite).MadeBy(records[0]) : composite;
    }

    extension<TSelf>(TSelf self) where TSelf : struct, IShape<TSelf>
    {
        /// <summary>
        /// The record of the operation that made this shape, while a <see cref="HistoryLog"/> is open; a struct holds none
        /// of its own. A <see cref="ModelShape"/> keeps it for good.
        /// </summary>
        internal ModelHistory? History => HistoryLog.Current?.Find(self.AsShape());

        /// <summary>This shape, noting in the open <see cref="HistoryLog"/> how it was made.</summary>
        internal TSelf MadeBy(ModelHistory? history)
        {
            HistoryLog.Current?.Note(self.AsShape(), history);
            return self;
        }

        /// <summary>
        /// This shape, noting in the open <see cref="HistoryLog"/> that a kernel algorithm made it from
        /// <paramref name="inputs"/>, by that algorithm's own history, after the records the inputs carry from earlier
        /// steps of the same operation. With no log open nothing is worked out, so a shape nobody asks about costs nothing
        /// more.
        /// </summary>
        /// <remarks>
        /// <paramref name="replaces"/> for one that puts a new sub-shape of the same kind in another's place (an offset), which is
        /// then gone (<see cref="ModelHistory.FromReplacing"/>). Only for an algorithm whose history names every sub-shape of its inputs that it copies (as the kernel does when
        /// it has to write into one), modified into its copy: one it doesn't name would be called new.
        /// </remarks>
        internal TSelf MadeFrom(ShapeHistory history, IReadOnlyList<Shape> inputs, bool replaces = false)
        {
            if (HistoryLog.Current is null)
                return self;
            // The kernel's history whole, as a Boolean's is: it already holds every relation, so nothing is asked again
            var step = replaces ? ModelHistory.FromReplacing(history, inputs, self.AsShape()) : ModelHistory.FromHistory(history, inputs);
            return self.MadeBy(ModelHistory.AfterSteps(inputs, step));
        }

        /// <summary>
        /// This shape, the record of the step that made it (a Boolean's) chained after those its <paramref name="inputs"/>
        /// carry from earlier steps of the same operation.
        /// </summary>
        internal TSelf AfterSteps(IReadOnlyList<Shape> inputs)
        {
            if (HistoryLog.Current is null || self.History is not { } step)
                return self;
            return self.MadeBy(ModelHistory.AfterSteps(inputs, step));
        }
    }
}

/// <summary>
/// While open, the records of the operations run on this async flow, by result: how a <see cref="ModelShape"/>'s operation
/// reads back what the kernel's shapes can't carry. Records cost the same with no log open; they just aren't kept.
/// </summary>
internal sealed class HistoryLog : IDisposable
{
    private static readonly AsyncLocal<HistoryLog?> Scope = new();
    private readonly HistoryLog? _outer;
    private readonly Dictionary<Shape, ModelHistory> _records = new(ShapeComparer.Same);
    private List<ModelShape>? _inputs;
    // Those of the inputs that work on the rest: what a cut takes away, what is joined on
    private HashSet<ModelShape>? _tools;
    // The frame the work runs in (InFrame), for a log opened in one: what it reads of the log round it is moved in, and its
    // records are moved out as it closes
    private readonly Kerf.Construction.LocalFrame? _frame;
    // Those read from the log round it
    private readonly Dictionary<Shape, ModelHistory>? _read;

    private HistoryLog(Kerf.Construction.LocalFrame? frame = null)
    {
        if (frame is not null)
            (_frame, _read) = (frame, new(ShapeComparer.Same));
        _outer = Scope.Value;
        Scope.Value = this;
    }

    /// <summary>The open log, if any.</summary>
    internal static HistoryLog? Current => Scope.Value;

    /// <summary>Opens a log, closed when disposed.</summary>
    internal static HistoryLog Open() => new();

    /// <summary>
    /// A log for work in <paramref name="frame"/>, reading the records of the log open round it, which has its own once it closes, as
    /// if the work had been done where the shapes are; null where no log is open.
    /// </summary>
    internal static HistoryLog? OpenIn(Kerf.Construction.LocalFrame frame) => Scope.Value is null ? null : new(frame);

    internal void Note(Shape shape, ModelHistory? history)
    {
        if (shape.IsDefault)
            return;
        if (history is null)
            _records.Remove(shape);
        else
            _records[shape] = history;
    }

    /// <summary>
    /// Notes an object the operation was given, so that the lineage of what it makes reads who made each of its sub-shapes
    /// (<see cref="ModelShape.MadeBy(ModelHistory?, CreditRule, string, IEnumerable{Shape}?, TagTrust, ModelHistory?, Transform3D?)"/>). A shape given as a kernel shape brings none:
    /// what came from it is unknown from this operation on.
    /// </summary>
    internal void Bring(IShape? input)
    {
        if (input is ModelShape model)
        {
            // Taken in by the step running, so what it makes carries the object's warnings among its inputs' (decision
            // 3032), though the operation was given its kernel shape
            model.TakeIn();
            (_inputs ??= []).Add(model);
        }
    }

    /// <summary>Notes the objects among the operation's inputs (see <see cref="Bring(IShape?)"/>).</summary>
    internal void Bring<T>(IEnumerable<T> inputs) where T : IShape
    {
        foreach (var input in inputs)
            Bring(input);
    }

    /// <summary>
    /// Notes the objects an operation works with on the one brought first (what is cut away, joined on or intersected with):
    /// inputs like the others, but a tag lost with one is no loss to warn of (the owner's ruling, 24 December 2026).
    /// </summary>
    internal void BringTools(IEnumerable<ModelShape> tools)
    {
        foreach (var tool in tools)
        {
            Bring(tool);
            if (!_inputs!.Take(_inputs!.Count - 1).Contains(tool, ReferenceEqualityComparer.Instance))
                (_tools ??= new(ReferenceEqualityComparer.Instance)).Add(tool);
        }
    }

    /// <summary>Whether an input was brought as a tool (<see cref="BringTools"/>).</summary>
    internal bool IsTool(ModelShape input) => _tools is not null && _tools.Contains(input);

    /// <summary>The objects the operation was given, as noted.</summary>
    internal IReadOnlyList<ModelShape> Inputs => _inputs ?? [];

    internal ModelHistory? Find(Shape shape)
    {
        if (shape.IsDefault)
            return null;
        if (_records.TryGetValue(shape, out var record) || _read is not null && _read.TryGetValue(shape, out record))
            return record;
        if (_frame is null || _outer!.Find(Relocation.Of(shape, new Passage(_frame, Out: true))) is not { } outside)
            return null;
        return _read![shape] = outside.Moved(new(_frame, Out: false));
    }

    /// <summary>Closes the log.</summary>
    public void Dispose()
    {
        Scope.Value = _outer;
        if (_frame is null || _outer is null)
            return;
        // One record may be several pieces'
        var moved = new Dictionary<ModelHistory, ModelHistory>(ReferenceEqualityComparer.Instance);
        foreach (var (shape, record) in _records)
        {
            if (!moved.TryGetValue(record, out var outside))
                moved[record] = outside = record.Moved(new(_frame, Out: true));
            _outer.Note(Relocation.Of(shape, new Passage(_frame, Out: true)), outside);
        }
    }
}
