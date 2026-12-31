using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// The operations of build123d (<c>extrude</c>, <c>fillet</c>, <c>mirror</c>, …) as static methods, for algebra mode:
/// bring them in with <c>using static Kerf.Modeling.Operations;</c> and write <c>Extrude(face, 5)</c>.
/// </summary>
/// <remarks>
/// <para>
/// Every operation returns a new shape and leaves its inputs as they were. Where build123d returns a Part, Sketch or
/// Curve according to the dimension of its inputs, the result is typed <see cref="Compound"/> and is one of those
/// classes at run time.
/// </para>
/// </remarks>
public static partial class Operations
{
    // ---- bounding_box ----

    /// <summary>
    /// The bounding boxes of the objects: as rectangular faces (a Sketch) where they are when every object is 2D and flat
    /// along one of the world's axes, otherwise as boxes (a Part), vertices being skipped. No objects give an empty Sketch.
    /// </summary>
    /// <returns>
    /// The boxes. Where an object's box fell back and was measured from a fine mesh instead (kernel decision 2798), its box is
    /// built from the measured box, a size to within its tolerance, and the kernel's note <c>measurement.box-measured</c>,
    /// saying the tolerance, is on the result. Where it couldn't be measured (the mesh failed, missed its deflection, or
    /// couldn't be kept to a hundredth of the face's size, as a box looser than that is no usable size), a failure naming the
    /// object: <see cref="ModelingDiagnostics.BoxNotKnown"/> where its box is only an
    /// enclosure, larger than it by an amount not known; <see cref="ModelingDiagnostics.BoxNotFinite"/> where it fell back to
    /// the whole space. A valid shape can have either, so they are failures a caller should expect, not misuse (kernel
    /// decision 2977).
    /// A vertex needs no box and is skipped, alone too. An object that needs a box but has no extent along an axis (a
    /// straight edge, or a planar face among solids) is a
    /// failure, <see cref="ModelingDiagnostics.ConstructionFailed"/>; one whose geometry is unbounded (a face on a whole
    /// plane), whose box is infinite by what it is, is <see cref="ModelingDiagnostics.BoxNotFinite"/> (decision 3374).
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
    public static Result<ModelShape> BoundingBox<T>(IEnumerable<T> shapes) where T : struct, IShape => BoundingBoxOf(Shapes(shapes));

    private static Result<ModelShape> BoundingBoxOf(IEnumerable<Shape> shapes, double? margin = null, IEnumerable<IShape>? given = null) =>
        Failures.Carrying(() =>
        {
            // Phase 5: in builder mode the objects default to the builder's object and the boxes are combined with mode
            if (shapes is null)
                throw new LayerArgumentNullException(nameof(shapes));
            var objectList = shapes.ToList();

            if (objectList.Count > 0 && objectList.All(o => o.IsEmpty))
                return NothingOf(objectList[0].Dim);

            // Only a size builds a box: a box known, or measured from a fine mesh to a stated tolerance (kernel decision 2798),
            // said by its note. An enclosure larger than the shape by an amount nobody knows would be read as the shape's size
            // (stock, packing, a pocket): the apex offset's was 33 times the volume of its measured box. A box that isn't finite
            // would stand for "anywhere" (kernel decision 2977). Each is a failure of a valid shape where a face's box fell
            // back; where the geometry itself is unbounded it is misuse
            var boxes = new BoundingBox?[objectList.Count];
            var notes = new List<Diagnostic>();
            double measured = 0;
            for (int i = 0; i < objectList.Count; i++)
            {
                var obj = objectList[i];
                if (obj.IsEmpty)
                {
                    // As before: an empty object among others is the empty box, which builds nothing
                    boxes[i] = obj.BoxWithWarnings();
                    continue;
                }
                if (margin is null && obj.TryAs<Vertex>(out _))
                    continue;
                var box = obj.CheckedBox();
                switch (box.Kind)
                {
                    case ShapeBoxKind.Known:
                        break;
                    case ShapeBoxKind.Measured:
                        notes.Add(box.Reason!.WithShapes(obj));
                        measured = Math.Max(measured, box.Tolerance);
                        break;
                    case ShapeBoxKind.Enclosure:
                        return Result<ModelShape>.Failure(Diagnostic.Error(ModelingDiagnostics.BoxNotKnown,
                            $"This {obj.ShapeType}'s box isn't known: a face's box fell back to a coarser enclosure, larger than it by an amount nobody knows, and it couldn't be measured from a mesh either (the mesh failed, missed its deflection, or couldn't be kept to a hundredth of the face's size), so no box can be built of it. {box.Reason!.Message}").WithShapes(obj));
                    default:
                        if (box.Reason!.TryGetValue("faces", out var faces) && faces > 0)
                            return Result<ModelShape>.Failure(Diagnostic.Error(ModelingDiagnostics.BoxNotFinite,
                                $"This {obj.ShapeType}'s box isn't finite: a face's box fell back to the whole space, where no finite bound could be proved, and it couldn't be measured from a mesh either (the mesh failed, missed its deflection, or couldn't be kept to a hundredth of the face's size), so no box can be built of it. {box.Reason.Message}").WithShapes(obj));
                        return Result<ModelShape>.Failure(Diagnostic.Error(ModelingDiagnostics.BoxNotFinite,
                            $"A box needs a finite extent, and this {obj.ShapeType}'s geometry is unbounded, so its box is infinite by what it is.").WithShapes(obj));
                }
                boxes[i] = box.Box;
                if (margin is { } by)
                {
                    // Moved in by half its least size or more, a box closes up
                    var least = Math.Min(box.Box.Size.X, Math.Min(box.Box.Size.Y, box.Box.Size.Z));
                    if (least + 2 * by <= Constants.Tolerance)
                        return Result<ModelShape>.Failure(Diagnostic.Error(ModelingDiagnostics.ConstructionFailed, string.Create(CultureInfo.InvariantCulture,
                            $"A margin of {by:G6} leaves nothing of this {obj.ShapeType}'s box, {box.Box.Size.X:G6} x {box.Box.Size.Y:G6} x {box.Box.Size.Z:G6}: it must be more than {-least / 2:G6}."))
                            .WithShapes(obj).WithValue(DiagnosticValue.Limit, -least / 2));
                    var grow = new Vector3D(by, by, by);
                    boxes[i] = new BoundingBox(box.Box.Minimum - grow, box.Box.Maximum + grow);
                }
            }

            ModelShape built;
            if (margin is null && objectList.All(o => o.Dim == 2) && boxes.All(b => b is { } box && IsFlat(box)))
                built = new Sketch(boxes.Select(b => (Shape)FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire(BoundsRectangle(b!.Value)), null, null)).ToList());
            else
            {
                var newObjects = new List<Shape>();
                for (int i = 0; i < objectList.Count; i++)
                {
                    if (boxes[i] is not { } bbox)
                        continue;
                    // No box of no thickness: a failure the geometry decides (a straight edge, a planar face among solids),
                    // not misuse, as a result op lets no exception out (decision 3374)
                    if (bbox.IsEmpty)
                        return Result<ModelShape>.Failure(Diagnostic.Error(ModelingDiagnostics.ConstructionFailed,
                            $"A box needs extent along every axis, and this {objectList[i].ShapeType} has nothing to bound: its box is empty.").WithShapes(objectList[i]));
                    if (IsFlat(bbox))
                        return Result<ModelShape>.Failure(Diagnostic.Error(ModelingDiagnostics.ConstructionFailed, string.Create(CultureInfo.InvariantCulture,
                            $"A box needs extent along every axis, and this {objectList[i].ShapeType} has {bbox.Size.X} x {bbox.Size.Y} x {bbox.Size.Z}.")).WithShapes(objectList[i]));
                    newObjects.Add(ShapeBuilders.BoxSolid(bbox.Size.X, bbox.Size.Y, bbox.Size.Z, Frame3D.At(bbox.Minimum)));
                }
                built = new Part(newObjects);
            }
            if (margin is not null)
            {
                // The box is exact, and as near the shape as the box it was measured from (decision 81211)
                Assured.Exact("a bounding box moved out by a margin: a box");
                if (measured > 0)
                    Assured.Figure(Figure.Measured(measured, boxes.OfType<BoundingBox>().SelectMany(b => new[] { b.Minimum, b.Maximum }).Max(Reach)));
                Assured.Inputs(given);
            }
            return Result<ModelShape>.Success(built, [.. notes]);
        });

    private static bool IsFlat(BoundingBox box) =>
        box.Size.X <= Constants.Tolerance || box.Size.Y <= Constants.Tolerance || box.Size.Z <= Constants.Tolerance;

    // The closed outline of a box flat along an axis, in the plane it lies in
    private static Point3D[] BoundsRectangle(BoundingBox box)
    {
        Point3D a = box.Minimum, c = box.Maximum;
        Point3D[] corners = box.Size.Z <= Constants.Tolerance
            ? [new(a.X, a.Y, (a.Z + c.Z) / 2), new(a.X, c.Y, (a.Z + c.Z) / 2), new(c.X, c.Y, (a.Z + c.Z) / 2), new(c.X, a.Y, (a.Z + c.Z) / 2)]
            : box.Size.Y <= Constants.Tolerance
                ? [new(a.X, (a.Y + c.Y) / 2, a.Z), new(a.X, (a.Y + c.Y) / 2, c.Z), new(c.X, (a.Y + c.Y) / 2, c.Z), new(c.X, (a.Y + c.Y) / 2, a.Z)]
                : [new((a.X + c.X) / 2, a.Y, a.Z), new((a.X + c.X) / 2, a.Y, c.Z), new((a.X + c.X) / 2, c.Y, c.Z), new((a.X + c.X) / 2, c.Y, a.Z)];
        return [.. corners, corners[0]];
    }

    // Each operation that takes shapes has one set of forms (rows 16 and 17 of the 0.11 API review, decision 3106):
    //   Op<T>(IEnumerable<T>) where T : struct, IShape  kernel shapes (List<Face>, ShapeList<Edge>, [face, face])
    //   Op(IEnumerable<IShape>)                        a mixture of objects and kernel shapes
    //   Op(IEnumerable<Part|Sketch|Curve>)              objects of one class, typed where the result's class follows it
    //   Op(IShape)                                     one shape of any kind
    //   Op(Part|Sketch|Curve)                          one object, typed where the result's class follows it
    // The struct constraint takes the generic out of overload resolution for objects, so a List<Box> binds to
    // IEnumerable<Part> by covariance, not to T = Box. The object forms read their objects inside the step, so the result
    // carries their earlier warnings (decision 3032).

    /// <inheritdoc cref="BoundingBox{T}(IEnumerable{T})"/>
    public static Result<ModelShape> BoundingBox(IEnumerable<IShape> shapes) => BoundingBoxOf(Shapes(shapes));

    /// <summary>The bounding boxes of the parts, as boxes in a Part.</summary>
    /// <inheritdoc cref="BoundingBox{T}(IEnumerable{T})"/>
    public static Result<Part> BoundingBox(IEnumerable<Part> shapes) => BoundingBoxOf(Shapes(shapes)).Narrowed<Part>();

    /// <inheritdoc cref="BoundingBox{T}(IEnumerable{T})"/>
    public static Result<ModelShape> BoundingBox(IShape shape) => BoundingBoxOf(Shapes<IShape>([shape]));

    /// <summary>The part's bounding box, as a box in a Part; an empty part gives an empty one.</summary>
    /// <inheritdoc cref="BoundingBox{T}(IEnumerable{T})"/>
    public static Result<Part> BoundingBox(Part shape)
    {
        LayerArgumentNullException.ThrowIfNull(shape);
        return shape.IsEmpty ? new Part() : BoundingBoxOf(Shapes<Part>([shape])).Narrowed<Part>();
    }

    /// <summary>
    /// The shape's bounding box, along the world's axes, moved out by <paramref name="margin"/> on every side, as a box in a Part: stock to cut
    /// a part from, or the space to keep clear round it. A negative margin moves the sides in. An empty shape gives an empty Part.
    /// </summary>
    /// <remarks>It is always a box: a flat shape's is as thick as twice the margin.</remarks>
    /// <returns>The box, or a failure: <see cref="ModelingDiagnostics.ConstructionFailed"/> where a margin moves the sides in past each other, with the
    /// margin it must be more than as its <see cref="DiagnosticValue.Limit"/>, and as <see cref="BoundingBox(Part)"/> fails.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="shape"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The margin isn't finite.</exception>
    public static Result<Part> BoundingBox(IShape shape, double margin)
    {
        LayerArgumentNullException.ThrowIfNull(shape);
        if (!double.IsFinite(margin))
            throw new LayerArgumentOutOfRangeException(nameof(margin), margin, "A margin must be finite.");
        if (shape.IsEmpty)
            return new Part();
        return BoundingBoxOf(Shapes<IShape>([shape]), margin, [shape]).Narrowed<Part>();
    }

    /// <summary>
    /// The sketch's bounding box: a rectangular face (a Sketch) where it is flat along one of the world's axes, otherwise a
    /// box (a Part). An empty sketch gives an empty Sketch.
    /// </summary>
    /// <inheritdoc cref="BoundingBox{T}(IEnumerable{T})"/>
    public static Result<ModelShape> BoundingBox(Sketch shape)
    {
        LayerArgumentNullException.ThrowIfNull(shape);
        return shape.IsEmpty ? new Sketch() : BoundingBoxOf(Shapes<Sketch>([shape]));
    }

    /// <inheritdoc cref="Mirror{T}(IEnumerable{T}, Frame3D)"/>
    public static ModelShape Mirror(IEnumerable<IShape> shapes, Frame3D about) => Failures.Step(() => MirrorCore(Shapes(shapes), Given(shapes), about));

    /// <inheritdoc cref="Mirror{T}(IEnumerable{T}, Frame3D)"/>
    public static ModelShape Mirror(IShape shape, Frame3D about) => Mirror(Single(shape), about);

    /// <inheritdoc cref="Offset{T}(IEnumerable{T}, double, ModelOffsetOptions?)"/>
    public static Result<ModelShape> Offset(IEnumerable<IShape> shapes, double amount, ModelOffsetOptions? options = null) =>
        Failures.Try(() => OffsetOrThrow(Shapes(shapes), amount, options, Given(shapes)));

    /// <inheritdoc cref="Offset{T}(IEnumerable{T}, double, ModelOffsetOptions?)"/>
    public static Result<ModelShape> Offset(IShape shape, double amount, ModelOffsetOptions? options = null) => Offset(Single(shape), amount, options);

    /// <inheritdoc cref="Project{T}(IEnumerable{T}, Frame3D)"/>
    public static Result<ModelShape> Project(IEnumerable<IShape> shapes, Frame3D workplane) => ProjectOf(Shapes(shapes), workplane);

    /// <inheritdoc cref="Project{T}(IEnumerable{T}, Frame3D)"/>
    public static Result<ModelShape> Project(IShape shape, Frame3D workplane) => Project(Single(shape), workplane);

    /// <inheritdoc cref="Scale{T}(IEnumerable{T}, double, Point3D?)"/>
    public static ModelShape Scale(IEnumerable<IShape> shapes, double by, Point3D? center = null)
    {
        LayerArgumentNullException.ThrowIfNull(shapes);
        var list = shapes as IReadOnlyList<IShape> ?? [.. shapes];
        return Failures.Step(() => ScaledKeeping(list, by, center, ScaleOf(Shapes(list), by, center)));
    }

    // One object scaled uniformly keeps its class, its figures and tolerances scaled with it, as Scaled(k) does (decision
    // 3430, round 4); several, or kernel shapes, state nothing
    private static ModelShape ScaledKeeping(IReadOnlyList<IShape> given, double by, Point3D? center, ModelShape made)
    {
        if (given is not [ModelShape model])
            return made;
        Assured.Keeps();
        return made.WithAssurance(model.AssuranceHeld?.Scaled(Math.Abs(by), ShapeTransforms.ScaleAbout(center ?? model.Placement.Origin, by)));
    }

    /// <inheritdoc cref="Scale{T}(IEnumerable{T}, Vector3D, Point3D?)"/>
    public static ModelShape Scale(IEnumerable<IShape> shapes, Vector3D by, Point3D? center = null)
    {
        // The same factor along every axis is a uniform scale (round 4)
        if (by.X == by.Y && by.Y == by.Z)
            return Scale(shapes, by.X, center);
        return Failures.Step(() => ScaleOf(Shapes(shapes), by, center));
    }

    /// <inheritdoc cref="Scale{T}(IEnumerable{T}, double, Point3D?)"/>
    public static ModelShape Scale(IShape shape, double by, Point3D? center = null) => Scale(Single(shape), by, center);

    /// <inheritdoc cref="Scale{T}(IEnumerable{T}, Vector3D, Point3D?)"/>
    public static ModelShape Scale(IShape shape, Vector3D by, Point3D? center = null) => Scale(Single(shape), by, center);

    /// <inheritdoc cref="Split{T}(IEnumerable{T}, Frame3D, Keep)"/>
    public static Result<ModelShape> Split(IEnumerable<IShape> shapes, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), plane, keep);

    /// <inheritdoc cref="Split{T}(IEnumerable{T}, IShape2D, Keep)"/>
    public static Result<ModelShape> Split(IEnumerable<IShape> shapes, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), tool, keep);

    /// <inheritdoc cref="Split{T}(IEnumerable{T}, Frame3D, Keep)"/>
    public static Result<ModelShape> Split(IShape shape, Frame3D plane, Keep keep = Keep.Top) => Split(Single(shape), plane, keep);

    /// <inheritdoc cref="Split{T}(IEnumerable{T}, IShape2D, Keep)"/>
    public static Result<ModelShape> Split(IShape shape, IShape2D tool, Keep keep = Keep.Top) => Split(Single(shape), tool, keep);

    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/>
    public static Result<Swept<ModelShape>> Sweep(IEnumerable<IShape> sections, IShape1D path, ModelSweepOptions? options = null)
    {
        var given = Listed(sections);
        return Failures.Try(() => SweepOrThrow(Shapes(given), path, options, given));
    }

    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IEnumerable{Edge}, ModelSweepOptions?)"/>
    public static Result<Swept<ModelShape>> Sweep(IEnumerable<IShape> sections, IEnumerable<Edge> path, ModelSweepOptions? options = null)
    {
        var given = Listed(sections);
        return Failures.Try(() => SweepOrThrow(Shapes(given), path, options, given));
    }

    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/>
    public static Result<Swept<ModelShape>> Sweep(IShape section, IShape1D path, ModelSweepOptions? options = null) => Sweep(Single(section), path, options);

    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IEnumerable{Edge}, ModelSweepOptions?)"/>
    public static Result<Swept<ModelShape>> Sweep(IShape section, IEnumerable<Edge> path, ModelSweepOptions? options = null) => Sweep(Single(section), path, options);

    /// <summary>A sketch swept along a path gives a <see cref="Part"/>.</summary>
    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/>
    public static Result<Swept<Part>> Sweep(Sketch section, IShape1D path, ModelSweepOptions? options = null) =>
        Sweep(Single(section), path, options).Map(s => s.As<Part>());

    /// <summary>A curve swept along a path gives a <see cref="Sketch"/>.</summary>
    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/>
    public static Result<Swept<Sketch>> Sweep(Curve section, IShape1D path, ModelSweepOptions? options = null) =>
        Sweep(Single(section), path, options).Map(s => s.As<Sketch>());

    /// <inheritdoc cref="Revolve(IShape, Axis3D, Angle?, ModelRevolveOptions?)"/>
    public static Result<Part> Revolve(IEnumerable<IShape> profiles, Axis3D axis, Angle? angle = null, ModelRevolveOptions? options = null)
    {
        var given = Listed(profiles);
        return Failures.Try(() => RevolveOrThrow(Shapes(given), axis, angle ?? Angle.FromDegrees(360.0), options ?? ModelRevolveOptions.Default, given));
    }

    // What an operation that consumes what it is given (a sweep, a loft, a revolution) was given, as objects where they are,
    // so its result knows what each sub-shape was derived from (decision 2759)
    private static List<IShape> Listed<T>(IEnumerable<T> shapes) where T : IShape
    {
        LayerArgumentNullException.ThrowIfNull(shapes);
        return [.. shapes.Select(s => (IShape)s)];
    }

    // One shape as a list of one, for the list's form that takes any shapes
    private static IEnumerable<IShape> Single(IShape shape)
    {
        LayerArgumentNullException.ThrowIfNull(shape);
        return [shape];
    }

    /// <inheritdoc cref="FillOutline{T}(IEnumerable{T})"/>
    /// <remarks>
    /// Tags on the vertices and edges of the curves given as objects are carried to the face's (decision 3404). Kernel
    /// edges and wires carry none, so a tagged curve's edges (or a constrained sketch's <c>SketchSolution.Edges()</c>) take
    /// none: give the <see cref="Curve"/> itself (<c>SketchSolution.ToCurve</c>); a tag asked of a face made from kernel
    /// edges says so.
    /// </remarks>
    public static Result<Sketch> FillOutline(IEnumerable<IShape> edges)
    {
        var given = Listed(edges);
        return FillOutlineOf(Shapes(given), given, () => Assured.Inputs(given));
    }

    /// <inheritdoc cref="FillOutline{T}(IEnumerable{T})"/>
    public static Result<Sketch> FillOutline(IShape edges) => FillOutline(Single(edges));

    /// <inheritdoc cref="Trace{T}(IEnumerable{T}, double)"/>
    public static Result<Sketch> Trace(IEnumerable<IShape> lines, double lineWidth = 1) => TraceOf(Shapes(lines), lineWidth);

    /// <inheritdoc cref="Trace{T}(IEnumerable{T}, double)"/>
    public static Result<Sketch> Trace(IShape lines, double lineWidth = 1) => Trace(Single(lines), lineWidth);

    // The objects among what an operation was given, whose lineage its result is credited from
    private static IReadOnlyList<ModelShape> Given<T>(IEnumerable<T> shapes) where T : IShape =>
        shapes is null ? [] : [.. shapes.OfType<ModelShape>()];

    // An operation's target given explicitly: an object brings its lineage (the caller passes it on), a kernel shape none
    private static Shape Given(IShape target)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        return Noted(target);
    }

    // A shape given, a kernel shape noted as one the operation was given (an object's is noted as its shape is read)
    private static Shape Noted(IShape given)
    {
        var shape = given.AsShape();
        if (given is not ModelShape)
            WarningLog.ReadKernelShape(shape);
        return shape;
    }

    private static IEnumerable<Shape> Shapes<T>(IEnumerable<T> shapes) where T : IShape
    {
        LayerArgumentNullException.ThrowIfNull(shapes);
        return shapes.Select(s => s is null ? throw new LayerArgumentNullException(nameof(shapes), "A shape is null.") : Noted(s));
    }

    /// <summary>
    /// The record of what an operation made of its <paramref name="inputs"/>, from the records its pieces carry in the open
    /// log; an empty one when it made nothing. Null if a step on the way recorded nothing, so the record wouldn't answer for
    /// the inputs: asking is then answered with a warning that it's unknown, rather than with a wrong list.
    /// </summary>
    private static ModelHistory? Recorded(IEnumerable<Shape> inputs, IReadOnlyCollection<Shape> pieces)
    {
        if (pieces.Count == 0)
            return new ModelHistory();
        if (!pieces.All(p => p.History is not null))
            return null;
        var record = ModelHistory.Of(pieces);
        return record is not null && record.AnswersFor(inputs) ? record : null;
    }

    // ---- chamfer ----

    /// <summary>
    /// <paramref name="target"/>, a 3D object, with the edges chamfered by <paramref name="distance"/> on both faces. Past a
    /// convex arc whose radius is no more than the distance on its face, it's refused, unless <paramref name="options"/> say to
    /// collapse such corners (<see cref="Kerf.Fillets.ChamferOptions.TightCorners"/>).
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No edges are given, or <paramref name="distance"/> isn't finite and more
    /// than zero.</exception>
    /// <exception cref="ArgumentException">The target isn't a 3D object.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.ChamferFailed"/> when the chamfer can't be built,
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> when an edge isn't the target's own (taken from another copy of it),
    /// carrying them.
    /// </returns>
    public static Result<Part> Chamfer(IShape target, IEnumerable<Edge> edges, double distance, Kerf.Fillets.ChamferOptions? options = null) =>
        Failures.Try(() => EdgeChamferOrThrow(target, edges, distance, null, null, null, options));

    /// <summary>
    /// <paramref name="target"/>, a 3D object, with the edges chamfered by <paramref name="distance"/> on
    /// <paramref name="reference"/> (by default each edge's first face) and <paramref name="secondDistance"/> on the other
    /// face; refused past tight corners as <see cref="Chamfer(IShape, IEnumerable{Edge}, double, Kerf.Fillets.ChamferOptions?)"/> is.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No edges are given, or a distance isn't finite and more than zero.</exception>
    /// <exception cref="ArgumentException">The target isn't a 3D object, or an edge isn't on <paramref name="reference"/>.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.ChamferFailed"/> when the chamfer can't be built,
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> when an edge or the reference face isn't the target's own, carrying them.
    /// </returns>
    public static Result<Part> Chamfer(IShape target, IEnumerable<Edge> edges, double distance, double secondDistance, Face? reference = null,
                                       Kerf.Fillets.ChamferOptions? options = null) =>
        Failures.Try(() => EdgeChamferOrThrow(target, edges, distance, secondDistance, null, reference, options));

    /// <summary>
    /// <paramref name="target"/>, a 3D object, with the edges chamfered by <paramref name="distance"/> on
    /// <paramref name="reference"/> (by default each edge's first face), the chamfer's face at <paramref name="angle"/> from
    /// it, whatever angle the faces meet at (decision 3104); refused past tight corners as
    /// <see cref="Chamfer(IShape, IEnumerable{Edge}, double, Kerf.Fillets.ChamferOptions?)"/> is. Where OCCT's chamfer by an
    /// angle fails on an edge between two planes, the same chamfer is built by its two distances, the second
    /// distance·sin(angle) / sin(opening + angle), the opening the angle the faces make.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No edges are given, <paramref name="distance"/> isn't finite and more
    /// than zero, or <paramref name="angle"/> isn't between 0° and 90° (both excluded).</exception>
    /// <exception cref="ArgumentException">The target isn't a 3D object, or an edge isn't on <paramref name="reference"/>.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.ChamferFailed"/> when the chamfer can't be built,
    /// <see cref="ModelingDiagnostics.NoSolution"/> where an edge's two planes make 180° or more with the angle, so the
    /// chamfer's face never meets the other face (the message gives the largest angle there),
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> when an edge or the reference face isn't the target's own, carrying them.
    /// </returns>
    public static Result<Part> Chamfer(IShape target, IEnumerable<Edge> edges, double distance, Angle angle, Face? reference = null,
                                       Kerf.Fillets.ChamferOptions? options = null) =>
        Failures.Try(() => EdgeChamferOrThrow(target, edges, distance, null, angle, reference, options));

    /// <summary>
    /// <paramref name="target"/>, a sketch (its faces, or a sheet), with the corners at the vertices chamfered by
    /// <paramref name="distance"/> along both edges.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="distance"/> isn't finite and more
    /// than zero.</exception>
    /// <returns>
    /// The sketch chamfered, or a failure: <see cref="ModelingDiagnostics.MixedDimensions"/> when it mixes faces or curves
    /// with loose points (carrying them), <see cref="ModelingDiagnostics.NoFaces"/> when it has only points.
    /// </returns>
    public static Result<Sketch> Chamfer(Sketch target, IEnumerable<Vertex> vertices, double distance) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, null, null, null)).Narrowed<Sketch>();

    /// <summary>
    /// <paramref name="target"/>, a sketch, with the corners at the vertices chamfered: <paramref name="distance"/> along
    /// <paramref name="reference"/> (by default each corner's first edge) and <paramref name="secondDistance"/> along the other.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or a distance isn't finite and more than zero.</exception>
    /// <returns>As <see cref="Chamfer(Sketch, IEnumerable{Vertex}, double)"/>'s.</returns>
    public static Result<Sketch> Chamfer(Sketch target, IEnumerable<Vertex> vertices, double distance, double secondDistance, Edge? reference = null) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, secondDistance, null, reference)).Narrowed<Sketch>();

    /// <summary>
    /// <paramref name="target"/>, a sketch, with the corners at the vertices chamfered: <paramref name="distance"/> along
    /// <paramref name="reference"/> (by default each corner's first edge), the chamfer's line at <paramref name="angle"/> from
    /// it whatever angle the corner's edges make (decision 3104): along the other edge, distance·sin(angle) / sin(corner +
    /// angle), which is distance·tan(angle) at a right-angled corner. It was build123d's distance·tan(angle) at every corner.
    /// Where the other edge is curved, the chamfer's line is drawn at the angle from the point at the distance along the
    /// reference, and the length along the curve to where it meets it is the second distance. The reference must be
    /// straight.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, <paramref name="distance"/> isn't finite and more
    /// than zero, or <paramref name="angle"/> isn't between 0° and 90° (both excluded).</exception>
    /// <returns>As <see cref="Chamfer(Sketch, IEnumerable{Vertex}, double)"/>'s, and <see cref="ModelingDiagnostics.NoSolution"/>
    /// where a corner of two straight edges and the angle make 180° or more, so the chamfer's line never meets the other edge
    /// (the message gives the largest angle there), where the line never meets a curved other edge, or where the reference
    /// edge at a corner is curved (give two distances there).</returns>
    public static Result<Sketch> Chamfer(Sketch target, IEnumerable<Vertex> vertices, double distance, Angle angle, Edge? reference = null) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, null, angle, reference)).Narrowed<Sketch>();

    /// <summary>
    /// <paramref name="target"/>, a curve (a wire's corners), with the corners at the vertices chamfered by
    /// <paramref name="distance"/> along both edges. The vertices at the ends of an open wire are skipped.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="distance"/> isn't finite and more
    /// than zero.</exception>
    /// <returns>
    /// The curve chamfered, or a failure: <see cref="ModelingDiagnostics.MixedDimensions"/> when it mixes curves with loose
    /// points (carrying them), <see cref="ModelingDiagnostics.NoFaces"/> when it has only points.
    /// </returns>
    public static Result<Curve> Chamfer(Curve target, IEnumerable<Vertex> vertices, double distance) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, null, null, null)).Narrowed<Curve>();

    /// <summary>As <see cref="Chamfer(Sketch, IEnumerable{Vertex}, double, double, Edge?)"/>, on a curve's corners.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or a distance isn't finite and more than zero.</exception>
    /// <returns>As <see cref="Chamfer(Curve, IEnumerable{Vertex}, double)"/>'s.</returns>
    public static Result<Curve> Chamfer(Curve target, IEnumerable<Vertex> vertices, double distance, double secondDistance, Edge? reference = null) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, secondDistance, null, reference)).Narrowed<Curve>();

    /// <summary>As <see cref="Chamfer(Sketch, IEnumerable{Vertex}, double, Angle, Edge?)"/>, on a curve's corners.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, <paramref name="distance"/> isn't finite and more
    /// than zero, or <paramref name="angle"/> isn't between 0° and 90° (both excluded).</exception>
    /// <returns>As <see cref="Chamfer(Curve, IEnumerable{Vertex}, double)"/>'s.</returns>
    public static Result<Curve> Chamfer(Curve target, IEnumerable<Vertex> vertices, double distance, Angle angle, Edge? reference = null) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, null, angle, reference)).Narrowed<Curve>();

    /// <summary>
    /// <paramref name="target"/>, a kernel face, sheet (a shell) or wire, or another object, with the corners at the vertices
    /// chamfered by <paramref name="distance"/> along both edges. The vertices at the ends of an open wire are skipped.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="distance"/> isn't finite and more
    /// than zero.</exception>
    /// <exception cref="ArgumentException">The target isn't a 1D, 2D or sheet object.</exception>
    /// <returns>
    /// The object chamfered (a Sketch or Curve), or a failure: <see cref="ModelingDiagnostics.MixedDimensions"/> when the
    /// object mixes faces or curves with loose points (carrying them), <see cref="ModelingDiagnostics.NoFaces"/> when it has
    /// only points.
    /// </returns>
    public static Result<ModelShape> Chamfer(IShape target, IEnumerable<Vertex> vertices, double distance) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, null, null, null));

    /// <summary>As <see cref="Chamfer(Sketch, IEnumerable{Vertex}, double, double, Edge?)"/>, on any 1D, 2D or sheet object.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or a distance isn't finite and more than zero.</exception>
    /// <exception cref="ArgumentException">The target isn't a 1D, 2D or sheet object.</exception>
    /// <returns>As <see cref="Chamfer(IShape, IEnumerable{Vertex}, double)"/>'s.</returns>
    public static Result<ModelShape> Chamfer(IShape target, IEnumerable<Vertex> vertices, double distance, double secondDistance, Edge? reference = null) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, secondDistance, null, reference));

    /// <summary>As <see cref="Chamfer(Sketch, IEnumerable{Vertex}, double, Angle, Edge?)"/>, on any 1D, 2D or sheet object.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, <paramref name="distance"/> isn't finite and more
    /// than zero, or <paramref name="angle"/> isn't between 0° and 90° (both excluded).</exception>
    /// <exception cref="ArgumentException">The target isn't a 1D, 2D or sheet object.</exception>
    /// <returns>As <see cref="Chamfer(IShape, IEnumerable{Vertex}, double)"/>'s.</returns>
    public static Result<ModelShape> Chamfer(IShape target, IEnumerable<Vertex> vertices, double distance, Angle angle, Edge? reference = null) =>
        Failures.Try(() => VertexChamferOrThrow(target, vertices, distance, null, angle, reference));

    // The refusals a caller can check without geometry (OPS-A, Q1): a size that isn't one, an angle outside (0°, 90°), an
    // empty selection. Python's "zero means not given" is gone: every size given is one. These bodies are the operations'
    // and the objects' shorthands' (FilletShorthands), which differ only in how a failure is given (decision 3105)
    internal static Part EdgeChamferOrThrow(IShape target, IEnumerable<Edge> edges, double distance, double? secondDistance, Angle? angle,
                                            Face? reference, Kerf.Fillets.ChamferOptions? options)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        var list = Selection(edges, nameof(edges), "edge", "to chamfer");
        ChamferSizes(distance, secondDistance, angle);
        return (Part)ChamferCore(Given(target), list, distance, secondDistance, angle, reference, options, target as ModelShape);
    }

    internal static ModelShape VertexChamferOrThrow(IShape target, IEnumerable<Vertex> vertices, double distance, double? secondDistance, Angle? angle,
                                                    Edge? reference)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        var list = Selection(vertices, nameof(vertices), "vertex", "to chamfer");
        ChamferSizes(distance, secondDistance, angle);
        return ChamferCore(Given(target), list, distance, secondDistance, angle, reference, null, target as ModelShape);
    }

    internal static Part EdgeFilletOrThrow(IShape target, IEnumerable<Edge> edges, double radius, ModelFilletOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        var list = Selection(edges, nameof(edges), "edge", "to fillet");
        FilletRadius(radius);
        return (Part)FilletCore(Given(target), list, radius, target as ModelShape, options);
    }

    // The edges filleted each as its spec says, or along their chains by laws: the body of Fillet's overloads for them and of the
    // objects' shorthands
    internal static Part EdgeFilletsOrThrow(IShape target, IEnumerable<Kerf.Fillets.EdgeFillet> edges, ModelFilletOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        LayerArgumentNullException.ThrowIfNull(edges);
        Kerf.Fillets.EdgeFillet[] specs = [.. edges];
        if (specs.Length == 0)
            throw new LayerArgumentOutOfRangeException(nameof(edges), "No edge is given to fillet.");
        foreach (var spec in specs)
        {
            // Zero only at one end of a radius that varies, where the round closes to the corner
            bool varies = spec.EndRadius is { } end && double.IsFinite(end) && end >= 0 && spec.Radius >= 0 && spec.Radius + end > 0;
            if (!double.IsFinite(spec.Radius) || (spec.EndRadius is null ? !(spec.Radius > 0) : !varies))
                throw new LayerArgumentOutOfRangeException(nameof(edges), spec, "A fillet's radius must be finite and more than zero (or zero at one end of the two where it varies).");
            // A law is the whole of the radius: `with` can set Radius and EndRadius on what Along made, and neither means anything there
            if (spec.Law is { } law && (spec.EndRadius is not null || spec.Radius != law.Size))
                throw new LayerArgumentException($"A fillet made by EdgeFillet.Along has its radius from its law, {law}: Radius and EndRadius can't be set on it. Make another by Along, or one with a radius and an end radius.", nameof(edges));
        }
        var shape = Given(target);
        using var log = HistoryLog.Open();
        log.Bring(target as ModelShape);
        if (shape.Dim != 3 || shape.IsShell())
            throw new LayerArgumentException("A fillet by edges takes a 3D object.", nameof(target));
        return (Part)InFrame.Run(FilletsNear, WarningLog.OpenIn, shape, (IReadOnlyList<Kerf.Fillets.EdgeFillet>)specs, options).Object();
    }

    [NearOrigin]
    private static Made FilletsNear(Shape shape, IReadOnlyList<Kerf.Fillets.EdgeFillet> specs, ModelFilletOptions? options)
    {
        double smallest = specs.Min(static s => Math.Max(s.Radius, s.EndRadius ?? 0));
        // Measured where a radius varies or the edges' radii differ; edges all given one constant radius are the plain overload's
        // fillet, and stated as that is: the same solid isn't measured by one overload and unverified by the other
        bool measured = specs.Any(static s => s.Law is not null || s.EndRadius is not null) || specs.Any(s => s.Radius != specs[0].Radius);
        var newPart = TopoUtil.As3D(shape).FilletedByOrThrow(specs, (options ?? ModelFilletOptions.Default).KernelFor(shape, smallest) with { MeasureRounds = measured }, Assured.Rounds);
        return new Made([newPart], static s => new Part(s), ModelHistory.Of([newPart]), CreditRule.Carry, "Fillet");
    }

    internal static Part LawFilletOrThrow(IShape target, IEnumerable<Edge> edges, Kerf.Fillets.RadiusLaw law, ModelFilletOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(edges);
        LayerArgumentNullException.ThrowIfNull(law);
        return EdgeFilletsOrThrow(target, edges.Select(e => Kerf.Fillets.EdgeFillet.Along(e, law)), options);
    }

    internal static ModelShape VertexFilletOrThrow(IShape target, IEnumerable<Vertex> vertices, double radius)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        var list = Selection(vertices, nameof(vertices), "vertex", "to fillet");
        FilletRadius(radius);
        return FilletCore(Given(target), list, radius, target as ModelShape);
    }

    private static List<Shape> Selection<T>(IEnumerable<T> items, string name, string what, string toDo) where T : IShape
    {
        LayerArgumentNullException.ThrowIfNull(items, name);
        List<Shape> list = [.. items.Select(i => i.AsShape())];
        if (list.Count == 0)
            throw new LayerArgumentOutOfRangeException(name, $"No {what} is given {toDo}.");
        return list;
    }

    private static void ChamferSizes(double distance, double? secondDistance, Angle? angle)
    {
        if (!(double.IsFinite(distance) && distance > 0))
            throw new LayerArgumentOutOfRangeException(nameof(distance), distance, "A chamfer's distance must be finite and more than zero.");
        if (secondDistance is { } second && !(double.IsFinite(second) && second > 0))
            throw new LayerArgumentOutOfRangeException(nameof(secondDistance), second, "A chamfer's distance must be finite and more than zero.");
        if (angle is { } a && !(a.Radians > 0 && a < Angle.RightAngle))
            throw new LayerArgumentOutOfRangeException(nameof(angle), a, "A chamfer's angle must be between 0° and 90°, both excluded.");
    }

    private static void FilletRadius(double radius)
    {
        if (!(double.IsFinite(radius) && radius > 0))
            throw new LayerArgumentOutOfRangeException(nameof(radius), radius, "A fillet's radius must be finite and more than zero.");
    }

    /// <summary>
    /// Faces sewn into one closed solid (decisions 3317 and 3611): patches (<see cref="Patch"/>), network surfaces, and the
    /// faces of sketches, parts and shells, meeting edge to edge within <see cref="EncloseOptions.Tolerance"/> (by default
    /// the larger of 1e-6 mm and 1e-9 of the faces' size), any surface. The solid is turned outward, its volume positive. <see cref="Sew"/> makes an open sheet of
    /// faces; <see cref="Openings"/> finds what keeps faces from closing.
    /// </summary>
    /// <remarks>
    /// Faces that cross one another are refused where a crossing is found, also one that lies wholly inside both faces. A narrow
    /// one can be missed (decision 95359), and one no deeper than the faces' own edges and corners state is warned of. Faces
    /// that had to be sewn a second time, with edges fitted closer, are enclosed only where they are proved not to cross.
    /// </remarks>
    /// <param name="surfaces">The faces, or shapes holding them.</param>
    /// <param name="options">The sewing tolerance; <see cref="EncloseOptions.Default"/> if null.</param>
    /// <returns>
    /// The solid, with the warning <see cref="ModelingDiagnostics.SewToleranceRaised"/> where the sewing closed a gap
    /// past the edges' own tolerances (the gap, where, and the sewn edges); or a failure:
    /// <see cref="ModelingDiagnostics.EncloseOpen"/> where the faces leave edges free (they are its shapes), followed by
    /// one <see cref="ModelingDiagnostics.EncloseOpening"/> for each opening, its loop and largest gap;
    /// <see cref="ModelingDiagnostics.EncloseNotManifold"/> where an edge is on more than two faces;
    /// <see cref="ModelingDiagnostics.EncloseInvalid"/> where sewing left a face out, made more than one shell, or the solid
    /// isn't valid; <see cref="ModelingDiagnostics.EncloseSelfIntersects"/> where faces cross away from their shared edges (within what
    /// those state, the warning <see cref="DiagnosticCode.FacesCross"/> instead);
    /// <see cref="ModelingDiagnostics.EncloseNoVolume"/> where they enclose none;
    /// <see cref="ModelingDiagnostics.NoFaces"/> where no faces were given.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="surfaces"/> is null.</exception>
    public static Result<Part> Enclose(IEnumerable<IShape> surfaces, EncloseOptions? options = null)
    {
        var given = Listed(surfaces);
        options ??= EncloseOptions.Default;
        return Failures.Try(() => EncloseCore(given, options.Tolerance));
    }

    private static Part EncloseCore(List<IShape> given, double? asked)
    {
        using var log = HistoryLog.Open();
        log.Bring(given);
        var faces = given.SelectMany(g => g.AsShape().IsDefault ? [] : g.AsShape().SubShapes<Face>().ToList()).ToList();
        if (faces.Count == 0)
            throw Failures.NoFaces("enclose", given.Select(g => g.AsShape()));
        double tolerance = Sewing.Tolerance(asked, faces, state: true);
        return Sewing.Sew(faces, tolerance, checkResult: true, "enclose", sewing => Enclosed(faces, sewing, tolerance));
    }

    // The one solid that the sewn faces bound, or why they don't
    private static Part Enclosed(List<Face> faces, Sewing.Sewn sewing, double tolerance)
    {
        var sewn = sewing.Shape;
        // Each edge's uses: once on each face it bounds, twice on a face it is a seam of
        var uses = sewing.FacesOf.ToDictionary(u => u.Key, u => u.Value.Count, ShapeComparer.Same);
        // A face the sewing left out (given twice, or lying on another) is the cause of whatever follows: said first
        var dropped = Sewing.Dropped(sewing, faces);
        if (dropped.Count > 0)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseInvalid, string.Create(CultureInfo.InvariantCulture,
                $"The faces don't make one solid: the sewing left out face{(dropped.Count == 1 ? "" : "s")} {string.Join(", ", dropped.Select(i => i + 1))} of the {faces.Count} given, as {(dropped.Count == 1 ? "it duplicates" : "they duplicate")} another (given twice, or lying on another face). Leave out the extra faces."))
                .WithValue("count", dropped.Count).WithShapes(dropped.Select(i => (Shape)faces[i]))]);
        var free = sewing.Free;
        if (free.Count > 0)
            throw Open(Sewing.Openings(sewing, faces), free, tolerance);
        Shape[] fins = [.. uses.Where(u => u.Value > 2).Select(u => u.Key)];
        if (fins.Length > 0)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseNotManifold, string.Create(CultureInfo.InvariantCulture,
                $"The faces don't bound one solid: sewn, {fins.Length} edge{(fins.Length == 1 ? " is" : "s are")} on more than two faces (a fin, or a face given twice), where each edge of a solid's skin is on two. Leave out the extra faces."))
                .WithValue("count", fins.Length).WithShapes(fins)]);
        var shells = sewn.SubShapes<Shell>().ToList();
        int sewnFaces = sewn.SubShapes<Face>().Count();
        // A face closed on itself (a sphere's, a torus's) is sewn to itself, a face rather than a shell: given alone, its
        // shell is made of it here (review 2, S3)
        if (shells.Count == 0 && sewnFaces == 1 && faces.Count == 1)
            shells = [Shell.Create(sewn.SubShapes<Face>())];
        // Every face given must be in the one shell: a closed face left beside it (no free edge, so not open) would be
        // dropped without a word (review 3, M2: a box and a sphere apart gave the box's 1000), and closed faces given
        // together are as many shells (review 3, N1)
        int shellFaces = shells.Count == 1 ? shells[0].SubShapes<Face>().Count() : 0;
        if (shells.Count != 1 || shellFaces != faces.Count)
        {
            int loose = sewn.SubShapes<Face>().Count(f => !shells.Any(sh => sh.SubShapes<Face>().Any(g => g.IsSame(f))));
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseInvalid, string.Create(CultureInfo.InvariantCulture,
                $"The faces don't make one solid: sewn, they are {shells.Count} shell{(shells.Count == 1 ? "" : "s")} and {loose} face{(loose == 1 ? "" : "s")} on {(loose == 1 ? "its" : "their")} own, from {faces.Count} faces given. A face closed on itself (a sphere's) given with others, or apart from them, makes no one solid with them."))
                .WithShapes([sewn])]);
        }
        var solid = Failures.Get(shells[0].MakeSolid(), () => "enclose").Shape;
        var report = solid.Validate();
        if (!report.IsValid)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseInvalid, "The solid the faces enclose isn't valid; the kernel's check follows.")
                .WithShapes([solid]), report.ToDiagnostic("The solid the faces enclose")]);
        var boxes = CheckCrossings(solid, tolerance);
        var volume = Failures.Get(solid.IntegrateVolume(), () => "enclose");
        if (volume < 0)
        {
            solid = solid.Reversed();
            volume = -volume;
        }
        // The solid's own box is worked out only for a volume its faces' boxes don't settle (decision 84204)
        if (!(volume > 1e-6 * LargestBox(boxes)))
        {
            var box = Failures.Get(solid.Bounds(), () => "enclose");
            double boxVolume = (box.Maximum.X - box.Minimum.X) * (box.Maximum.Y - box.Minimum.Y) * (box.Maximum.Z - box.Minimum.Z);
            if (!(volume > 1e-6 * boxVolume))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseNoVolume, string.Create(CultureInfo.InvariantCulture,
                    $"The faces close but enclose no volume to speak of: {volume:G3} mm³, under a millionth of their box's {boxVolume:G3}."))
                    .WithValue("volume", volume).WithShapes([solid])]);
        }
        var part = new Part((Shape)solid);
        return (Part)part.MadeBy(ModelHistory.FromAlgorithm(sewing.History, faces.Select(f => (Shape)f), solid), CreditRule.Carry, "Enclose");
    }

    // More than the volume of the box of a solid whose faces have these boxes: that box and their union hold the same faces,
    // each to the kernel's tolerance, so no side of it is three times the union's diagonal. Infinite where a face's box
    // isn't known, and the solid's may not be either
    private static double LargestBox(List<(BoundingBox? Box, bool Known)> boxes)
    {
        if (boxes.Count == 0 || boxes.Any(b => !b.Known || b.Box is null))
            return double.PositiveInfinity;
        double side = 3 * boxes.Select(b => b.Box!.Value).Aggregate((a, b) => a.Union(b)).Size.Magnitude;
        return side * side * side;
    }

    // The solid's faces checked for crossing one another (decision 3317): the kernel's validity check doesn't look, and a
    // solid whose faces cross has the wrong volume. Each pair of faces whose boxes meet is sectioned; what the section finds
    // away from the edges and vertices the two share is a crossing. The faces' boxes are returned
    private static List<(BoundingBox? Box, bool Known)> CheckCrossings(Solid solid, double tolerance)
    {
        Exception? unproved = null;
        var faces = solid.SubShapes<Face>().ToList();
        // Made ready once each, as they are wanted; none where a face can't be followed
        var sampled = new Dictionary<int, FacesCross.Sampled?>();
        FacesCross.Sampled? Sampled(int k) => sampled.TryGetValue(k, out var had) ? had : sampled[k] = FacesCross.Sampled.Of(faces[k]);
        var overlaps = new List<Diagnostic>();
        var boxes = faces.Select(f => (Box: f.Bounds().TryGetValue(out var b) ? b : (BoundingBox?)null, Known: f.CheckedBounds().IsKnown)).ToList();
        for (int i = 0; i < faces.Count; i++)
            for (int j = i + 1; j < faces.Count; j++)
            {
                if (boxes[i].Box is not { } a || boxes[j].Box is not { } b)
                    continue;
                double gap = 1e-6;
                if (a.Minimum.X > b.Maximum.X + gap || b.Minimum.X > a.Maximum.X + gap || a.Minimum.Y > b.Maximum.Y + gap || b.Minimum.Y > a.Maximum.Y + gap
                    || a.Minimum.Z > b.Maximum.Z + gap || b.Minimum.Z > a.Maximum.Z + gap)
                    continue;
                var shared = faces[i].SubShapes<Edge>().Where(e => faces[j].SubShapes<Edge>().Any(o => o.IsSame(e))).ToList();
                var corners = faces[i].SubShapes<Vertex>().Where(v => faces[j].SubShapes<Vertex>().Any(o => o.IsSame(v))).ToList();
                double near = Math.Max(1e-5, 10 * faces[i].SubShapes<Edge>().Concat(faces[j].SubShapes<Edge>()).Max(e => e.Tolerance));
                bool OnShared(Point3D p) =>
                    shared.Any(e => MeasureOperations.Distance(e, ShapeFactory.VertexAt(p)).TryGetValue(out var d) && d.Value <= near)
                    || corners.Any(v => v.Point.DistanceTo(p) <= near);
                var section = Kerf.Booleans.BooleanOperations.Section([faces[i]], [faces[j]]);
                // Faces tangent along the edge they share (a fillet's cylinder into its corner sphere) can fail the exact
                // section: tried again with a fuzzy tolerance of 1e-6, or the pair's largest edge tolerance if more, which
                // is under the distance from a shared edge where a crossing counts (decision 3616)
                if (!section.IsSuccess)
                {
                    double fuzzy = Math.Max(1e-6, faces[i].SubShapes<Edge>().Concat(faces[j].SubShapes<Edge>()).Max(e => e.Tolerance));
                    var again = Kerf.Booleans.BooleanOperations.Section([faces[i]], [faces[j]], new Kerf.Booleans.BooleanOptions { FuzzyTolerance = fuzzy });
                    if (again.IsSuccess)
                        section = again;
                }
                // The kernel's section can fail with the faces in one order and not in the other: asked the other way round, a crossing it
                // finds counts as any, but that it finds none counts only with the proof that there is none, for these two faces here and for
                // the whole solid below (decision 95358)
                bool turned = !section.IsSuccess;
                var failed = section;
                if (turned)
                    section = Kerf.Booleans.BooleanOperations.Section([faces[j]], [faces[i]]);
                if (!section.TryGetValue(out var cut))
                    throw Unchecked();
                Exception Unchecked() => Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseInvalid, string.Create(CultureInfo.InvariantCulture,
                        $"The faces couldn't be checked for crossing one another: the kernel's section of faces {i + 1} and {j + 1} of the solid failed, its diagnostics following."))
                        .WithShapes([faces[i], faces[j]]), .. failed.Diagnostics]);
                Point3D? crossing = null;
                foreach (var edge in cut.Shape.SubShapes<Edge>())
                {
                    if (edge.IsDegenerate || !edge.TryGetCurve(out var curve, out var range) || curve is null)
                        continue;
                    foreach (var f in (ReadOnlySpan<double>)[0.5, 0.25, 0.75])
                    {
                        var p = curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * f);
                        if (!OnShared(p))
                        {
                            crossing = p;
                            break;
                        }
                    }
                    if (crossing is not null)
                        break;
                }
                if (crossing is null)
                    foreach (var vertex in cut.Shape.SubShapes<Vertex>())
                        if (!OnShared(vertex.Point))
                        {
                            crossing = vertex.Point;
                            break;
                        }
                if (crossing is { } at)
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseSelfIntersects, string.Create(CultureInfo.InvariantCulture,
                        $"The faces cross one another: two of them meet at {Formatting.Point(at)}, away from the edges they share, so the solid would pass through itself (the validity check passes it, but its volume is wrong). Patch or trim the faces so that they meet only at their edges."))
                        .WithShapes([faces[i], faces[j]])]);
                // The section can miss a crossing and still say that it succeeded, so it is looked for on the faces themselves: one past what
                // the two faces state is refused, one past the tolerance asked and within that is said (decision 95359). Two planes meet in a line
                if (!(faces[i].GeometryKind == GeometryKind.Plane && faces[j].GeometryKind == GeometryKind.Plane)
                    && Sampled(i) is { } one && Sampled(j) is { } two && FacesCross.Deepest(one, two, tolerance) is { } found)
                {
                    double stated = Math.Max(one.Loosest, tolerance) + Math.Max(two.Loosest, tolerance);
                    if (found.Depth > stated)
                        throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.EncloseSelfIntersects, string.Create(CultureInfo.InvariantCulture,
                            $"The faces cross one another: two of them meet at {Formatting.Point(found.At)}, away from the edges they share, and go {found.Depth:G3} mm past each other, so the solid would pass through itself (the validity check passes it, but its volume is wrong). Patch or trim the faces so that they meet only at their edges."))
                            .WithShapes([faces[i], faces[j]]).WithValue("depth", found.Depth)]);
                    overlaps.Add(Diagnostic.Warning(DiagnosticCode.FacesCross, string.Create(CultureInfo.InvariantCulture,
                        $"Two faces pass through each other near {Formatting.Point(found.At)}, by {found.Depth:G3} mm: more than the tolerance of {tolerance:G3} mm asked, but no more than the {stated:G3} mm that their edges and corners state, so the solid is built."))
                        .WithShapes([faces[i], faces[j]]).WithValue("depth", found.Depth));
                }
                if (turned && !FacesApart.AreProved(faces[i], faces[j], tolerance))
                    throw Unchecked();
                if (turned)
                    unproved ??= Unchecked();
            }
        // Built only because of a section turned round, it is held to what a part of the sewing's second try is: every two faces proved clear
        // of each other, and none to fold or go through itself. The sections of the others could have missed a crossing
        if (unproved is not null && !(FacesApart.AreProved(solid, tolerance, out _, out _) && FacesApart.AreUnfolded(solid, tolerance)))
            throw unproved;
        foreach (var overlap in overlaps)
            WarningLog.Raise(overlap);
        return boxes;
    }

    // A sheet of faces sewn into one shell, each face's record kept (before D3, the public Shell.MakeSheet)
    private static Shell SewnSheet(IEnumerable<Face> faces, bool mergeCoplanar = false)
    {
        var list = faces.ToList();
        if (mergeCoplanar)
            list = TwoD.MergeCoplanarFaces(list).Faces;
        return ShellExtensions.SewnSheet(list, list.Select(f => ModelHistory.Of([f])).OfType<ModelHistory>().ToList());
    }

    private static ModelShape ChamferCore(Shape target, IEnumerable<Shape> objects, double length, double? length2, Angle? angle, Shape? reference,
                                          Kerf.Fillets.ChamferOptions? options, ModelShape? given)
    {
        using var log = HistoryLog.Open();
        log.Bring(given);
        // Python's truthiness: a zero length2 or angle counts as not given. The public forms refuse zero since OPS-A (Q1), so
        // these are only the checks of old
        bool hasLength2 = length2 is { } l2 && l2 != 0;
        bool hasAngle = angle is { } a && a.Degrees != 0;
        if (hasLength2 && hasAngle)
            throw new LayerArgumentException("Only one of length2 or angle should be provided");
        // The angle is the one asked at every edge and corner (decision 3104): in 3D the kernel's chamfer by an angle from the
        // reference face, in 2D each corner's second length by its own angle (Chamfers2D). It was build123d's length·tan(angle),
        // that angle only where the faces or edges meet at 90°
        Angle? byAngle = hasAngle ? angle : null;
        if (reference.HasValue && !(hasLength2 || hasAngle))
            throw new LayerArgumentException("reference can only be used in conjunction with length2 or angle");
        var distance2 = length2 ?? length;

        // Phase 5: in builder mode the target is the builder's object, and the result replaces it
        if (objects is null)
            throw new LayerArgumentException("No objects provided");
        IReadOnlyList<Shape> chosen = [.. objects];
        Made Near() => InFrame.Run(ChamferNear, WarningLog.OpenIn, target, chosen, length, distance2, byAngle, reference, options);
        bool moved = target.Dim == 3 && Kerf.Construction.LocalFrame.For([target, .. chosen, .. reference is { } r ? (Shape[])[r] : []]) is not null;
        return (moved ? OrInPlace(Near, () => ChamferNear(target, chosen, length, distance2, byAngle, reference, options)) : Near()).Object();
    }

    /// <summary>
    /// A 3D chamfer made near the origin (<see cref="InFrame"/>), or, where it can't be built there, <paramref name="here"/>, where the part
    /// is (decision 95856). Where neither can be, the failure and the warnings are the first's; else those of the one made, alone.
    /// </summary>
    internal static Made OrInPlace(Func<Made> near, Func<Made> here)
    {
        ModelingException failed;
        IReadOnlyList<Diagnostic> warned;
        using (var first = WarningLog.TryingAll())
        {
            try
            {
                var made = near();
                first.Stands();
                return made;
            }
            catch (ModelingException e) when (MayBuildInPlace(e))
            {
                (failed, warned) = (e, first.Raised);
            }
            catch
            {
                first.Stands();
                throw;
            }
        }

        using (var second = WarningLog.TryingAll())
        {
            try
            {
                var made = here();
                second.Stands();
                return made;
            }
            catch (ModelingException)
            {
                // Said below as the first's
            }
        }
        foreach (var warning in warned)
            WarningLog.Raise(warning);
        throw failed;
    }

    // Only where every error is that it wasn't built, or came out broken: what can turn on the last digits of the coordinates, as the
    // kernel's own frame for fillets has it (LocalFrame.AccuracyFailure). A refusal of what was asked, or of what was built for a reason a
    // check found (it reaches a feature, crosses itself, is off its distance), is the answer: the same check far off, where coordinates have
    // fewer digits, could miss it. A work limit spent says how the coordinates fell, not what the part is (decision 95857)
    private static bool MayBuildInPlace(ModelingException failure) => failure.Diagnostics.All(d => !d.IsError || NotBuilt.Contains(d.Code));

    private static readonly HashSet<DiagnosticCode> NotBuilt =
    [
        ModelingDiagnostics.ChamferFailed, DiagnosticCode.InvalidResult, DiagnosticCode.NotConverged, DiagnosticCode.EngineFault,
        Kerf.Fillets.FilletDiagnostics.Failed, Kerf.Fillets.FilletDiagnostics.InterruptedByFault, Kerf.Fillets.FilletDiagnostics.WalkingFailed,
        Kerf.Fillets.FilletDiagnostics.NoStartingSolution, Kerf.Fillets.FilletDiagnostics.ConnectionError, Kerf.Fillets.FilletDiagnostics.TangencyError,
        Kerf.Fillets.FilletDiagnostics.TwistedSurface, Kerf.Fillets.FilletDiagnostics.NoFace, Kerf.Fillets.FilletDiagnostics.WorkLimitReached,
    ];

    [NearOrigin]
    private static Made ChamferNear(Shape target, IReadOnlyList<Shape> objects, double length, double distance2, Angle? byAngle, Shape? reference,
                                    Kerf.Fillets.ChamferOptions? options)
    {
        var objectList = objects.ToList();
        Edge? referenceEdge = reference is { IsDefault: false } re && re.IsEdge() ? (Edge)re : null;
        Face? referenceFace = reference is { IsDefault: false } rf && rf.IsFace() ? (Face)rf : null;

        if (target.IsShell())
        {
            var newFaces = EditSheetFaces(target, objectList, "chamfer",
                                          (face, inFace) => face.Chamfer2DOrThrow(length, distance2, inFace, referenceEdge, byAngle));
            var sheet = SewnSheet(newFaces);
            return new Made([(Shape)sheet], static s => new Sketch(s[0]), ModelHistory.Of([sheet]), CreditRule.Carry, "Chamfer") { Gone = objectList };
        }

        switch (target.Dim)
        {
            case 3:
            {
                if (!objectList.All(o => o.IsEdge()))
                    throw new LayerArgumentException("3D chamfer operation takes only Edges");
                var newPart = TopoUtil.As3D(target).ChamferedOrThrow(length, distance2, byAngle, objectList.Select(o => (Edge)o), referenceFace, options);
                return new Made([newPart], static s => new Part(s), ModelHistory.Of([newPart]), CreditRule.Carry, "Chamfer") { Trust = TagTrust.Pieces };
            }
            case 2:
            {
                if (!objectList.All(o => o.IsVertex()))
                    throw new LayerArgumentException("2D chamfer operation takes only Vertices");
                ThrowIfForeign(target, objectList, "to chamfer");
                var newFaces = new List<Face>();
                foreach (var face in target.Faces())
                {
                    var inFace = face.Vertices().Where(v => objectList.Contains(v, ShapeComparer.Same)).ToList();
                    newFaces.Add(inFace.Count > 0 ? face.Chamfer2DOrThrow(length, distance2, inFace, referenceEdge, byAngle) : Kept(face));
                }
                return new Made([.. newFaces.Select(f => (Shape)f)], static s => new Sketch(s), ModelHistory.Of(newFaces), CreditRule.Carry, "Chamfer") { Gone = objectList };
            }
            case 1:
            {
                if (!objectList.All(o => o.IsVertex()))
                    throw new LayerArgumentException("1D fillet operation takes only Vertices");
                ThrowIfForeign(target, objectList, "to chamfer");
                return EditCurve("Chamfer", target, objectList, (wire, inWire) => wire.Chamfer2DOrThrow(length, distance2, inWire, referenceEdge, byAngle));
            }
            default:
                throw DimensionFailure("chamfer", target);
        }
    }

    // A target a fillet or chamfer can't work on: a sketch's faces with loose points beside them, or points alone
    // (failures), or no shape at all (misuse, as before)
    private static Exception DimensionFailure(string what, Shape target) =>
        target.IsDefault ? new LayerArgumentException("Invalid object dimension")
        : target.Dim is null ? Failures.MixedDimensions(what, target)
        : Failures.NoFaces(what, [target], "no faces or curves were given");

    // ---- fillet ----

    /// <summary><paramref name="target"/>, a 3D object, with the edges filleted, the rounds fitted to
    /// <paramref name="options"/>' tolerance (<see cref="ModelFilletOptions.Tolerance"/>).</summary>
    /// <remarks>
    /// 3D fillets propagate along chains of tangent edges (around a rounded slot, or the top of a box whose vertical edges
    /// were rounded earlier), which OpenCascade offers no way to stop: fillet the whole chain in one call, with the radius
    /// that suits it.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No edges are given, or <paramref name="radius"/> isn't finite and more
    /// than zero.</exception>
    /// <exception cref="ArgumentException">The target isn't a 3D object.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.FilletFailed"/> when the fillet can't be built,
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> when an edge isn't the target's own (taken from another copy of
    /// it), carrying them.
    /// </returns>
    public static Result<Part> Fillet(IShape target, IEnumerable<Edge> edges, double radius, ModelFilletOptions? options = null) =>
        Failures.Try(() => EdgeFilletOrThrow(target, edges, radius, options));

    /// <summary>
    /// <paramref name="target"/>, a 3D object, with the edges filleted by a radius that varies along them: from one radius to another
    /// (<see cref="Kerf.Fillets.RadiusLaw.Linear"/>, <see cref="Kerf.Fillets.RadiusLaw.Smooth"/>), by a spline
    /// (<see cref="Kerf.Fillets.RadiusLaw.Spline"/>), one radius made smaller only where it wouldn't fit
    /// (<see cref="Kerf.Fillets.RadiusLaw.TaperToFit"/>), or the round one width across (<see cref="Kerf.Fillets.RadiusLaw.ChordWidth"/>).
    /// </summary>
    /// <remarks>
    /// The law runs along the whole chain of tangent edges each edge belongs to, by length, in the direction of the first edge given on
    /// the chain (from its <c>PositionAt(0)</c> to its <c>PositionAt(1)</c>); on a closed chain it starts where that edge does and must end at the
    /// radius it starts at. A radius of zero at an end closes the round to the corner there. How far each round is from the surface
    /// its ball sweeps is measured, and stated in the part's <see cref="ModelShape.Assurance"/>: of every law, one that comes to a
    /// single radius all along too (<see cref="Kerf.Fillets.RadiusLaw.TaperToFit"/> where the radius fits), which the fillet by that
    /// radius builds the same and doesn't measure.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="target"/>, <paramref name="edges"/> or <paramref name="law"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No edges are given.</exception>
    /// <exception cref="ArgumentException">The target isn't a 3D object.</exception>
    /// <returns>
    /// The part, or a failure: <see cref="ModelingDiagnostics.FilletFailed"/> when the fillet can't be built, the kernel's reason among
    /// its diagnostics: a radius that doesn't fit is <see cref="Kerf.Fillets.FilletDiagnostics.TooLarge"/>, saying where and how much
    /// of the law does; <see cref="ModelingDiagnostics.ForeignSelection"/> when an edge isn't the target's own.
    /// </returns>
    public static Result<Part> Fillet(IShape target, IEnumerable<Edge> edges, Kerf.Fillets.RadiusLaw law, ModelFilletOptions? options = null) =>
        Failures.Try(() => LawFilletOrThrow(target, edges, law, options));

    /// <summary>
    /// <paramref name="target"/>, a 3D object, with each edge filleted as its own spec says: a radius for each edge in one call
    /// (<c>new EdgeFillet(edge, 2)</c>), or one that varies (<c>new EdgeFillet(edge, 2, 5)</c>, <c>EdgeFillet.Along(edge, law)</c>).
    /// </summary>
    /// <remarks>
    /// A constant radius is its edge's own; edges tangent to it that are given none take it too. A radius that varies runs along the
    /// whole chain of tangent edges, as <see cref="Fillet(IShape, IEnumerable{Edge}, Kerf.Fillets.RadiusLaw, ModelFilletOptions?)"/>'s does;
    /// all the edges of one chain take one law, or each its own constant radius, not both, and round a closed chain a radius can't
    /// vary from one value to another (<c>new EdgeFillet(edge, 2, 5)</c> is refused there). Where a radius varies or the edges'
    /// radii differ, how far each round is from the surface its ball sweeps is measured, and stated in the part's
    /// <see cref="ModelShape.Assurance"/>. Edges all given the one constant radius are the fillet
    /// <see cref="Fillet(IShape, IEnumerable{Edge}, double, ModelFilletOptions?)"/> makes of them, the same part stated the same way.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No edges are given, or a radius isn't finite and more than zero (zero at one end
    /// of a radius that varies is).</exception>
    /// <exception cref="ArgumentException">The target isn't a 3D object.</exception>
    /// <returns>As <see cref="Fillet(IShape, IEnumerable{Edge}, Kerf.Fillets.RadiusLaw, ModelFilletOptions?)"/>.</returns>
    public static Result<Part> Fillet(IShape target, IEnumerable<Kerf.Fillets.EdgeFillet> edges, ModelFilletOptions? options = null) =>
        Failures.Try(() => EdgeFilletsOrThrow(target, edges, options));

    /// <summary>
    /// <paramref name="target"/>, a sketch (its faces, or a sheet), with the corners at the vertices filleted.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="radius"/> isn't finite and
    /// more than zero.</exception>
    /// <returns>
    /// The sketch filleted, or a failure: <see cref="ModelingDiagnostics.MixedDimensions"/> when it mixes faces or curves
    /// with loose points (carrying them), <see cref="ModelingDiagnostics.NoFaces"/> when it has only points.
    /// </returns>
    public static Result<Sketch> Fillet(Sketch target, IEnumerable<Vertex> vertices, double radius) =>
        Failures.Try(() => VertexFilletOrThrow(target, vertices, radius)).Narrowed<Sketch>();

    /// <summary>
    /// <paramref name="target"/>, a curve (a wire's corners), with the corners at the vertices filleted. The vertices at the
    /// ends of an open wire are skipped.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="radius"/> isn't finite and
    /// more than zero.</exception>
    /// <returns>
    /// The curve filleted, or a failure: <see cref="ModelingDiagnostics.MixedDimensions"/> when it mixes curves with loose
    /// points (carrying them), <see cref="ModelingDiagnostics.NoFaces"/> when it has only points.
    /// </returns>
    public static Result<Curve> Fillet(Curve target, IEnumerable<Vertex> vertices, double radius) =>
        Failures.Try(() => VertexFilletOrThrow(target, vertices, radius)).Narrowed<Curve>();

    /// <summary>
    /// <paramref name="target"/>, a kernel face, sheet (a shell) or wire, or another object, with the corners at the vertices
    /// filleted. The vertices at the ends of an open wire are skipped.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="vertices"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="radius"/> isn't finite and
    /// more than zero.</exception>
    /// <exception cref="ArgumentException">The target isn't a 1D, 2D or sheet object.</exception>
    /// <returns>
    /// The object filleted (a Sketch or Curve), or a failure: <see cref="ModelingDiagnostics.MixedDimensions"/> when the
    /// object mixes faces or curves with loose points (carrying them), <see cref="ModelingDiagnostics.NoFaces"/> when it has
    /// only points.
    /// </returns>
    public static Result<ModelShape> Fillet(IShape target, IEnumerable<Vertex> vertices, double radius) =>
        Failures.Try(() => VertexFilletOrThrow(target, vertices, radius));

    private static ModelShape FilletCore(Shape target, IEnumerable<Shape> objects, double radius, ModelShape? given, ModelFilletOptions? options = null)
    {
        using var log = HistoryLog.Open();
        log.Bring(given);
        // Phase 5: in builder mode the target is the builder's object, and the result replaces it
        if (objects is null)
            throw new LayerArgumentException("No objects provided");
        return InFrame.Run(FilletNear, WarningLog.OpenIn, target, (IReadOnlyList<Shape>)[.. objects], radius, options).Object();
    }

    [NearOrigin]
    private static Made FilletNear(Shape target, IReadOnlyList<Shape> objects, double radius, ModelFilletOptions? options)
    {
        var objectList = objects.ToList();

        if (target.IsShell())
        {
            var sheet = SewnSheet(EditSheetFaces(target, objectList, "fillet", (face, inFace) => face.Fillet2DOrThrow(radius, inFace)));
            return new Made([(Shape)sheet], static s => new Sketch(s[0]), ModelHistory.Of([sheet]), CreditRule.Carry, "Fillet") { Gone = objectList };
        }

        switch (target.Dim)
        {
            case 3:
            {
                if (!objectList.All(o => o.IsEdge()))
                    throw new LayerArgumentException("3D fillet operation takes only Edges");
                var newPart = TopoUtil.As3D(target).FilletedOrThrow(radius, objectList.Select(o => (Edge)o), (options ?? ModelFilletOptions.Default).KernelFor(target, radius),
                                                                      // A round that isn't the ball's arc has its figures stated, as those of a law are
                                                                      options is { Section: not Kerf.Fillets.FilletSection.Circular } ? Assured.Rounds : null);
                return new Made([newPart], static s => new Part(s), ModelHistory.Of([newPart]), CreditRule.Carry, "Fillet") { Trust = TagTrust.Pieces };
            }
            case 2:
            {
                if (!objectList.All(o => o.IsVertex()))
                    throw new LayerArgumentException("2D fillet operation takes only Vertices");
                ThrowIfForeign(target, objectList, "to fillet");
                var newFaces = new List<Face>();
                foreach (var face in target.Faces())
                {
                    var inFace = face.Vertices().Where(v => objectList.Contains(v, ShapeComparer.Same)).ToList();
                    newFaces.Add(inFace.Count > 0 ? face.Fillet2DOrThrow(radius, inFace) : Kept(face));
                }
                return new Made([.. newFaces.Select(f => (Shape)f)], static s => new Sketch(s), ModelHistory.Of(newFaces), CreditRule.Carry, "Fillet") { Gone = objectList };
            }
            case 1:
            {
                if (!objectList.All(o => o.IsVertex()))
                    throw new LayerArgumentException("1D fillet operation takes only Vertices");
                ThrowIfForeign(target, objectList, "to fillet");
                return EditCurve("Fillet", target, objectList, (wire, inWire) => wire.Fillet2DOrThrow(radius, inWire));
            }
            default:
                throw DimensionFailure("fillet", target);
        }
    }

    /// <summary>
    /// The faces of a sheet, those with the given vertices on their free boundary edited (chamfered or filleted in 2D).
    /// </summary>
    private static List<Face> EditSheetFaces(Shape target, List<Shape> objectList, string operation, Func<Face, List<Vertex>, Face> edit)
    {
        // build123d's messages name BuildSheet, which handles sheets in builder mode
        if (!objectList.All(o => o.IsVertex()))
            throw new LayerArgumentException($"A sheet's {operation} takes only vertices.");
        ThrowIfForeign(target, objectList, $"to {operation}");
        var targetFaces = target.Faces();
        foreach (var vertex in objectList)
        {
            var supportingFaces = targetFaces.Where(f => f.Vertices().Any(v => v.IsSame(vertex))).ToList();
            if (supportingFaces.Count != 1)
                throw new LayerArgumentException($"A sheet's {operation} vertices must be on the free boundary of one face.");
            if (supportingFaces[0].GeometryKind != GeometryKind.Plane)
                throw new LayerArgumentException($"Only a sheet's planar faces can take a {operation}.");
        }
        var newFaces = new List<Face>();
        foreach (var face in targetFaces)
        {
            var inFace = face.Vertices().Where(v => objectList.Contains(v, ShapeComparer.Same)).ToList();
            newFaces.Add(inFace.Count > 0 ? edit(face, inFace) : Kept(face));
        }
        return newFaces;
    }

    /// <summary>
    /// Fails with <see cref="ModelingDiagnostics.ForeignSelection"/> if any of the vertices isn't <paramref name="target"/>'s own,
    /// as the 3D operations do for edges. A 2D edit finds a face's corners by identity, so it left another copy's corners as
    /// they were without a word; a 1D one finds them by position, so it edited the corners of an equal copy and threw for a
    /// moved one (Swarf's request 14).
    /// </summary>
    private static void ThrowIfForeign(Shape target, List<Shape> vertices, string purpose)
    {
        if (Failures.Foreign(target.Vertices().Select(v => (Shape)v), vertices, "vertex", purpose) is { } foreign)
            throw foreign;
    }

    /// <summary>
    /// A 1D object with the corners at the vertices chamfered or filleted (<paramref name="edit"/>, given each wire and its
    /// inner vertices): a line object as a plain wire, and each separate piece of a curve, those without a vertex given
    /// kept as they are. 0.6.0 edited the curve's first piece and dropped the rest (unit 16F).
    /// </summary>
    private static Made EditCurve(string name, Shape target, List<Shape> vertices, Func<Wire, List<Vertex>, Wire> edit)
    {
        List<Wire> wires = target.IsWire() ? [(Wire)target] : [.. target.Wires()];
        // A curve of loose edges (a compound of them, no wire) is edited as the wires its edges join into end to end;
        // it read wires[0] of none, .NET's index exception out of a result op (review 2)
        if (wires.Count == 0)
            wires = [.. OneD.EdgesToWires(target.Edges())];
        if (wires.Count == 0)
            throw Failures.Expected(name == "Fillet" ? ModelingDiagnostics.FilletFailed : ModelingDiagnostics.ChamferFailed,
                                    $"The curve has no edges, so it has no corners to {name.ToLowerInvariant()}.");
        if (wires.Count == 1)
        {
            var made = edit(wires[0], InnerVertices(wires[0], vertices));
            return new Made([(Shape)made], static s => new Curve(s[0]), ModelHistory.Of([made]), CreditRule.Carry, name) { Gone = vertices };
        }
        // Each vertex goes to the piece it's a corner of (the wire edits find their corners by position, too); one on none
        // goes to the first, whose edit says it isn't on the wire
        var pieces = wires.Select(_ => new List<Shape>()).ToList();
        foreach (var vertex in vertices)
        {
            var point = ((Vertex)vertex).Point;
            var index = wires.FindIndex(w => w.Vertices().Any(v => v.Point.IsNear(point)));
            pieces[index < 0 ? 0 : index].Add(vertex);
        }
        var newWires = wires.Select((wire, i) => pieces[i].Count > 0 ? edit(wire, InnerVertices(wire, pieces[i])) : Kept(wire)).ToList();
        return new Made([.. newWires.Select(w => (Shape)w)], static s => new Curve(s), ModelHistory.Of(newWires), CreditRule.Carry, name) { Gone = vertices };
    }

    // A face or wire an edit left as it was, noted as kept, so the edit's record names it among what it started from
    private static T Kept<T>(T shape) where T : struct, IShape<T> => shape.MadeBy(new ModelHistory([shape.AsShape()]));

    /// <summary>The vertices without those at the ends of an open wire, which can't be chamfered or filleted.</summary>
    private static List<Vertex> InnerVertices(Wire wire, List<Shape> vertices)
    {
        if (wire.IsClosed)
            return [.. vertices.Select(v => (Vertex)v)];
        var start = wire.PositionAt(0);
        var end = wire.PositionAt(1);
        return [.. vertices.Select(v => (Vertex)v).Where(v =>
            !(TopologyUtils.IsCloseB((v.Point - start).Magnitude, 0.0) || TopologyUtils.IsCloseB((v.Point - end).Magnitude, 0.0)))];
    }

    // ---- mirror ----

    /// <summary>The objects mirrored about a plane.</summary>
    /// <returns>A Part, Sketch or Curve when the objects are all 3D, 2D or 1D; otherwise a Compound.</returns>
    /// <exception cref="ArgumentException">No objects are given.</exception>
    /// <remarks>
    /// The mirror is a copy: what <see cref="ModelShape.FacesMadeBy(ModelShape, MadeByIncluding)"/> calls made by it, each
    /// face remembering the face it copies (<see cref="MadeByIncluding.Copies"/>). Each face is what it copies placed again,
    /// as <c>part.Mirror(plane)</c> places it, so it isn't derived from it, and what is made on it is found asked of the
    /// object mirrored (<see cref="ModelShape.FacesDerivedFrom{T}(IEnumerable{T}, ModelShape, bool)"/>).
    /// </remarks>
    public static ModelShape Mirror<T>(IEnumerable<T> shapes, Frame3D about) where T : struct, IShape => Failures.Step(() => MirrorCore(Shapes(shapes), [], about));

    internal static ModelShape MirrorCore(IEnumerable<Shape> objects, IReadOnlyList<ModelShape> given, Frame3D about)
    {
        // Phase 5: in builder mode the objects default to the builder's object and the result is combined with mode;
        // BuildSheet mirrors faces into its sheet
        if (objects is null)
            throw new LayerArgumentNullException(nameof(objects));
        using var log = HistoryLog.Open();
        log.Bring(given);
        var objectList = objects.ToList();
        var mirrored = objectList.Select(o => o.Mirrored(about)).ToList();
        return OfInputDimension(objectList, mirrored).MadeBy(Recorded(objectList, mirrored), CreditRule.CopyAll, "Mirror", moved: Transform3D.Mirror(about));
    }

    /// <summary>
    /// A compound of the results, as a Part, Sketch or Curve when the inputs are all of that dimension (build123d's
    /// <c>all(obj._dim == n for obj in object_list)</c>, true of no inputs).
    /// </summary>
    private static ModelShape OfInputDimension(IReadOnlyList<Shape> inputs, IEnumerable<Shape> results)
    {
        var compound = TopoUtil.MakeCompoundOf(results);
        if (inputs.All(o => o.Dim == 3))
            return new Part(compound);
        if (inputs.All(o => o.Dim == 2))
            return new Sketch(compound);
        if (inputs.All(o => o.Dim == 1))
            return new Curve(compound);
        return new Assembly(compound);
    }

    /// <summary>Nothing, as the object of a dimension.</summary>
    private static ModelShape NothingOf(int? dimension) => dimension switch
    {
        1 => new Curve(),
        2 => new Sketch(),
        3 => new Part(),
        _ => new Assembly(TopoUtil.EmptyCompound()),
    };

    // ---- offset ----

    /// <summary>
    /// The objects offset by <paramref name="amount"/>, outwards when positive: edges and wires (joined into one wire) are
    /// offset in their plane, faces have their outer wire offset out and their holes in, and solids are offset, with the
    /// faces among <see cref="ModelOffsetOptions.Openings"/> left open (a hollow box with no lid). <see cref="ModelOffsetOptions.Join"/> shapes the
    /// corners.
    /// </summary>
    /// <param name="shapes">Edges, wires, faces, solids or compounds of them.</param>
    /// <param name="amount">The offset distance: positive outwards, negative inwards.</param>
    /// <param name="options">Faces left open, the corners, the side and closing of an edge's offset; null for the defaults.</param>
    /// <returns>
    /// A Part, Sketch or Curve when the objects are all 3D, 2D or 1D; otherwise a Compound. A failure,
    /// <see cref="ModelingDiagnostics.ForeignSelection"/>, when an opening isn't a face of the objects (taken from another
    /// copy of the part), carrying it.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
    /// <exception cref="ArgumentException">One of the objects can't be offset.</exception>
    public static Result<ModelShape> Offset<T>(IEnumerable<T> shapes, double amount, ModelOffsetOptions? options = null) where T : struct, IShape =>
        Failures.Try(() => OffsetOrThrow(Shapes(shapes), amount, options, []));

    // A face's boundary loop offset in its plane: one wire, none when it closes up, or the pieces it splits into
    private static List<Wire> OffsetLoop(Wire loop, double amount, JoinKind kind, double? minEdgeLength)
    {
        List<Wire> wires;
        try
        {
            wires = [AsWire(loop.Offset2D(amount, kind).AsShape())];
        }
        catch (InvalidOperationException e) when (OneD.PiecesOf(e) is { } pieces)
        {
            wires = [.. pieces.Select(OneD.OffsetCurvesToBSplines)];
        }
        wires = minEdgeLength is { } min ? [.. wires.Select(w => w.FixDegenerateEdges(min))] : wires;
        // A loop whose offset came out open bounds no face: a failure with the offset's code, never Face.Make's
        // ArgumentException out of an operation that returns a result (Liberation Sans's S offset by 0.7, its offset curves
        // fitted as B-splines no longer meeting)
        if (wires.Any(w => !w.IsClosed))
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed,
                                    $"The offset by {Formatting.Number(amount)} in the plane failed: the offset of a face's closed outline came out open, so it bounds no face.");
        return wires;
    }

    // Faces of a sketch are offset each by itself, so they can grow into each other, and an outline that closes round a gap (an e's
    // mouth) leaves the gap a face over the other, both from the same face: kept as they are, and warned of, as the area counts
    // them more than once (decision 3673). Only faces whose boxes share an inside are intersected, at about a millisecond a
    // pair, so once an overlap is known only so many more are looked at as the faces are many: the warning is never lost, but
    // its figures are then the least there is
    private static void WarnOfOverlaps(List<Shape> faces, List<int> sources)
    {
        int most = Math.Max(16, faces.Count / 8);
        var boxed = faces.Select((f, i) => (Face: f, Source: sources[i], Box: f.Bounds(false)))
            .Where(f => f.Box is { IsSuccess: true, Value.IsEmpty: false }).Select(f => (f.Face, f.Source, Box: f.Box.Value)).OrderBy(f => f.Box.Minimum.X).ToList();
        int pairs = 0, gaps = 0, tried = 0;
        double area = 0, gapArea = 0;
        bool cutShort = false;
        var overlapping = new List<Shape>();
        for (int i = 0; i < boxed.Count && !cutShort; i++)
            for (int j = i + 1; j < boxed.Count && boxed[j].Box.Minimum.X < boxed[i].Box.Maximum.X; j++)
            {
                var (one, other) = (boxed[i], boxed[j]);
                if (one.Box.Disjoint(other.Box))
                    continue;
                if (tried >= most && pairs + gaps > 0)
                {
                    cutShort = true;
                    break;
                }
                tried++;
                if (!Kerf.Booleans.BooleanOperations.Intersect([one.Face], [other.Face]).TryGetValue(out var shared))
                    continue;
                double both = shared.Shape.Faces().Sum(f => f.Area);
                if (!(both > Constants.Tolerance * Constants.Tolerance))
                    continue;
                if (one.Source == other.Source)
                {
                    gaps++;
                    gapArea += both;
                }
                else
                {
                    pairs++;
                    area += both;
                }
                overlapping.AddRange([one.Face, other.Face]);
            }
        if (pairs + gaps == 0)
            return;
        string least = cutShort ? "at least " : "";
        var said = new List<string>();
        if (pairs > 0)
            said.Add($"{least}{pairs} pair(s) of the faces have grown into each other, sharing {least}{Formatting.Number(area)} mm² added up pair by pair, which the area counts more than once");
        if (gaps > 0)
            said.Add($"{least}{gaps} gap(s) that an outline closed round, of {least}{Formatting.Number(gapArea)} mm², are left as faces and not holes, so the area is over by twice that");
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.OffsetFacesOverlap,
                $"Faces overlap once offset, as each outline is offset by itself: {string.Join("; ", said)}.{(cutShort ? $" Only {tried} pairs were looked at." : "")}")
            .WithShapes([.. overlapping.Distinct(ShapeComparer<Shape>.Same)])
            .WithValue("count", pairs).WithValue("area", area).WithValue("gaps", gaps).WithValue("gap-area", gapArea).WithValue("cut-short", cutShort ? 1 : 0));
    }

    // A join the offset can't build is its refusal, said as the kernel's offsets say it, not an exception out of a result (decision 3680)
    private static void ThrowIfTangentJoin(JoinKind join)
    {
        if (join == JoinKind.Tangent)
            throw Failures.Expected(Kerf.Offsets.OffsetDiagnostics.JoinRefused,
                                    "JoinKind.Tangent isn't built by an offset: use JoinKind.Arc to round its corners, or JoinKind.Intersection to keep them sharp.");
    }

    internal static ModelShape OffsetOrThrow(IEnumerable<Shape> objects, double amount, ModelOffsetOptions? options, IReadOnlyList<ModelShape> given)
    {
        using var log = HistoryLog.Open();
        log.Bring(given);
        options ??= ModelOffsetOptions.Default;
        ThrowIfTangentJoin(options.Join);
        // Phase 5: in builder mode the objects default to the builder's object, and the result replaces it by default
        if (objects is null)
            throw new LayerArgumentNullException(nameof(objects));
        return InFrame.Run(OffsetNear, WarningLog.OpenIn, (IReadOnlyList<Shape>)[.. objects], amount, options).Object();
    }

    [NearOrigin]
    private static Made OffsetNear(IReadOnlyList<Shape> objects, double amount, ModelOffsetOptions options)
    {
        var (openings, kind, side, closed, minEdgeLength) = ((IEnumerable<Face>)options.Openings, options.Join, options.Side, options.Closed, options.MinEdgeLength);
        var objectList = objects.ToList();

        var edges = new List<Edge>();
        var faces = new List<Face>();
        var solids = new List<Solid>();
        foreach (var obj in objectList)
        {
            switch (TopoUtil.Typed(obj))
            {
                case Compound compound:
                    edges.AddRange(compound.ElementsOfType<Edge>());
                    edges.AddRange(new ShapeList<Wire>(compound.ElementsOfType<Wire>()).Edges());
                    faces.AddRange(compound.ElementsOfType<Face>());
                    solids.AddRange(compound.ElementsOfType<Solid>());
                    break;
                case Solid solid:
                    solids.Add(solid);
                    break;
                case Face face:
                    faces.Add(face);
                    break;
                case Edge edge:
                    edges.Add(edge);
                    break;
                case Wire wire:
                    edges.AddRange(wire.Edges());
                    break;
                default:
                    throw new LayerArgumentException($"Unsupported type {TopoUtil.KindName(obj)} for {obj.Describe()}");
            }
        }

        var newFaces = new List<Shape>();
        // For each of them, which of the faces it is from
        var madeFrom = new List<int>();
        int closedUp = 0;
        for (int source = 0; source < faces.Count; source++)
        {
            var face = faces[source];
            // An outer wire offset inwards may close up (the face goes) or split at a waist (a face for each piece); a hole
            // may close up (it goes) or split (each piece is cut away). Any other failure is the offset's (unit 12S: it was
            // taken for a hole closing up, and the hole silently left out)
            var outerWires = OffsetLoop(face.OuterWire().ValueOrFailure(), amount, kind, minEdgeLength);
            var innerWires = face.InnerWires().SelectMany(w => OffsetLoop(w, -amount, kind, minEdgeLength)).ToList();
            int before = newFaces.Count;
            foreach (var outerWire in outerWires)
            {
                // Inner wires may go beyond the outer wire, so they're cut away as faces
                var newFace = FaceExtensions.MakeFromWires(outerWire, null, null);
                if ((newFace.NormalAt() - face.NormalAt()).Magnitude > 0.001)
                    newFace = (Face)(-newFace);
                if (innerWires.Count > 0)
                {
                    // build123d would fail here on a cut into several pieces (it asks the face, not the result, to unwrap
                    // itself); the pieces are kept instead, and a cut that leaves nothing leaves no face
                    var subtraction = newFace.Cut(innerWires.Select(w => FaceExtensions.MakeFromWires(w, null, null)));
                    newFaces.AddRange(subtraction.Faces().Select(f => (Shape)f));
                }
                else
                    newFaces.Add(newFace);
            }
            madeFrom.AddRange(Enumerable.Repeat(source, newFaces.Count - before));
            if (newFaces.Count == before)
                closedUp++;
        }
        if (amount > 0)
            WarnOfOverlaps(newFaces, madeFrom);
        if (closedUp > 0)
        {
            // Nothing left is a failure, as for a curve; a face of several that closes up is left out, with a warning
            if (closedUp == faces.Count && edges.Count == 0 && solids.Count == 0)
                throw Failures.Expected(ModelingDiagnostics.OffsetFailed,
                                        $"The offset by {Formatting.Number(amount)} in the plane leaves nothing: the shape closes up at that distance.");
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.OffsetFailed,
                                             $"{closedUp} of the {faces.Count} faces close up when offset by {Formatting.Number(amount)} and are left out."));
        }

        var newWires = new List<Shape>();
        if (edges.Count > 0)
        {
            // The line itself is offset, not a copy made from its ends: its placement says which plane it was drawn on
            var offsetLine = edges.Count == 1 && edges[0].GeometryKind == GeometryKind.Line
                ? edges[0].Offset2D(amount, kind, side, closed)
                : WireExtensions.MakeWireOrEmpty(edges).Offset2D(amount, kind, side, closed);
            newWires.Add(minEdgeLength is { } min ? AsWire(offsetLine.AsShape()).FixDegenerateEdges(min) : offsetLine.AsShape());
        }

        var openingList = openings?.ToList() ?? [];
        // An opening from another copy of the part would be in none of its solids, and the solid offset closed without a word
        if (Failures.Foreign(objectList.SelectMany(o => o.Faces()).Select(f => (Shape)f), openingList, "face", "to leave open") is { } foreign)
            throw foreign;
        var newSolids = Shape3DExtensions.Walled(solids, solid =>
        {
            var solidFaces = solid.Faces();
            var openingsInThisSolid = openingList.Where(f => solidFaces.Contains(f, ShapeComparer<Face>.Same)).ToList();
            return solid.Offset3D(openingsInThisSolid, amount, options.Tolerance, kind);
        });

        List<Shape> made = [.. newWires, .. newFaces, .. newSolids];
        var record = Recorded(objectList, made);
        ModelHistory? partial = null;
        // A shell keeps every face it doesn't open as a wall: a record that doesn't say where one of them, or one of their edges
        // or vertices, went would call its kept self new. What is left of an opening (its rim, an edge between two openings
        // cut where the walls meet it) must be named too. Failing either, the record is dropped and Select.New says it
        // doesn't know (decisions 2763, 2765)
        if (record is not null && openingList.Count > 0)
        {
            var walls = solids.SelectMany(s => s.Faces()).Where(f => !openingList.Contains(f, ShapeComparer<Face>.Same)).Select(f => (Shape)f);
            if (!record.KeepsAllOf(walls, TopoUtil.MakeCompound(made), everyPiece: true, alsoPiecesOf: openingList.Select(f => (Shape)f)))
                (record, partial) = (null, record);
        }
        // A solid's offset rebuilds its faces, which stay their makers' as their sources are gone; a shell's walls offset from
        // the walls it keeps are its own (rule B). Inwards, the rim of an opening is the opening trimmed and stays its maker's;
        // outwards, the rim (or the band round a side opening) lies beside the opening, not on it, and the owner ruled it the
        // shell's, derived from the opening (27 November 2026): an exception to rule B, keyed on the direction, never the
        // geometry (decision 2758)
        var (shellRecord, madeFromGone) = Outwards(record, openingList, amount);
        return new Made(made, m => OfInputDimension(objectList, m), shellRecord, CreditRule.Carry, openingList.Count > 0 ? "Shell" : "Offset")
        {
            Gone = madeFromGone, Trust = TagTrust.Replaces | TagTrust.Alike, Partial = partial,
        };
    }

    // A shell's record as the owner ruled (decision 2758): grown outwards, each opening's rim, or band round a side opening,
    // is generated from the opening rather than modified from it, and is the shell's, though the opening is gone
    private static (ModelHistory? Record, IReadOnlyList<Shape>? MadeFromGone) Outwards(ModelHistory? record, List<Face> openings, double thickness)
    {
        if (openings.Count == 0 || thickness <= 0)
            return (record, null);
        var gone = openings.Select(f => (Shape)f).ToList();
        return (record?.GeneratingInsteadOfModifying(gone), gone);
    }

    /// <summary>The part offset: its solids, with <see cref="ModelOffsetOptions.Openings"/> left open.</summary>
    public static Result<Part> Offset(Part shape, double amount, ModelOffsetOptions? options = null) =>
        Failures.Try(() => OffsetOrThrow([(Shape)shape], amount, options, [shape])).Narrowed<Part>();

    /// <summary>The sketch offset: its faces' outer wires out and their holes in.</summary>
    public static Result<Sketch> Offset(Sketch shape, double amount, ModelOffsetOptions? options = null) =>
        Failures.Try(() => OffsetOrThrow([(Shape)shape], amount, options, [shape])).Narrowed<Sketch>();

    /// <summary>The curve offset in its plane.</summary>
    public static Result<Curve> Offset(Curve shape, double amount, ModelOffsetOptions? options = null) =>
        Failures.Try(() => OffsetOrThrow([(Shape)shape], amount, options, [shape])).Narrowed<Curve>();

    // ---- hollow ----

    /// <summary>
    /// The part shelled to <paramref name="thickness"/> (positive outwards, negative inwards), with the faces among
    /// <see cref="ModelOffsetOptions.Openings"/> removed to open it; with none, a closed hollow solid (where <c>Offset</c> would
    /// give the solid grown or shrunk). <see cref="ModelOffsetOptions.Join"/> shapes the corners; the options for edges don't
    /// apply. <c>part.Hollow(faces, thickness)</c> is its shorthand, which throws the failure as a
    /// <see cref="ModelingException"/>. A tapered extrusion (along its profile's normal, its caps the only faces left open)
    /// is shelled exactly, with no 3D offset: its other side is its own sides moved by the thickness (kernel decisions
    /// 2918 to 2920); with the arc join outwards, or a concave corner the arc join would round about a curved edge, it is
    /// shelled as any other solid. Where the openings leave a wall inwards in several solids, as round a blind pocket, the part has them
    /// all, with the warning <c>offset.not-connected-shell</c>, whose value <c>solids</c> is their number (kernel decision 89307).
    /// </summary>
    /// <returns>
    /// The part, or a failure: the kernel's <c>offset.too-large</c> or <c>offset.faces-meet</c> where the thickness doesn't
    /// fit, saying what does; <see cref="ModelingDiagnostics.OffsetFailed"/> where the shell can't be built otherwise;
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> where an opening isn't the part's own, carrying it; for a tapered
    /// extrusion, <see cref="ModelingDiagnostics.TaperChangesShape"/> or <see cref="ModelingDiagnostics.TaperCornerGap"/>
    /// where its other side's outline would change shape, the most thickness that keeps it as the
    /// <see cref="DiagnosticValue.Limit"/>.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><see cref="ModelOffsetOptions.Join"/> is neither JoinKind.Arc nor JoinKind.Intersection,
    /// or <paramref name="thickness"/> is zero or not a number.</exception>
    /// <exception cref="InvalidOperationException">The part is empty: misuse, as for <c>Measure</c>.</exception>
    public static Result<Part> Hollow(Part target, double thickness, ModelOffsetOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        // Misuse throws before the operation runs, so it isn't read as the hollow's failure
        target.NeedsGeometry("shell to hollow");
        if (!double.IsFinite(thickness) || thickness == 0)
            throw new LayerArgumentOutOfRangeException(nameof(thickness), thickness, "A hollow's thickness must be a non-zero number.");
        options ??= ModelOffsetOptions.Default;
        return Failures.Try(() => HollowOrThrow(target, thickness, options));
    }

    // The hollow with its record where its shell has one (a tapered extrusion's, decision 2918; the kernel's hollow keeps
    // none): its walls and caps kept, carried as they were made, the inside its own, as Offset with openings records it
    private static Part HollowOrThrow(Part target, double thickness, ModelOffsetOptions options)
    {
        using var log = HistoryLog.Open();
        log.Bring(target);
        ThrowIfTangentJoin(options.Join);
        target.NeedsGeometry("shell to hollow");
        return (Part)InFrame.Run(HollowNear, WarningLog.OpenIn, target.Shape, thickness, options).Object();
    }

    [NearOrigin]
    private static Made HollowNear(Shape target, double thickness, ModelOffsetOptions options)
    {
        var made = TopoUtil.As3D(target).Hollow(options.Openings, thickness, options.Tolerance, options.Join);
        var openingList = options.Openings.ToList();
        var record = Recorded([target], [made]);
        if (record is not null)
        {
            var walls = target.Solids().SelectMany(s => s.Faces()).Where(f => !openingList.Contains(f, ShapeComparer<Face>.Same)).Select(f => (Shape)f);
            if (!record.KeepsAllOf(walls, made, everyPiece: true, alsoPiecesOf: openingList.Select(f => (Shape)f)))
                record = null;
        }
        var (shellRecord, madeFromGone) = Outwards(record, openingList, thickness);
        return new Made([made], static m => new Part(m[0]), shellRecord, CreditRule.Carry, "Shell") { Gone = madeFromGone, Trust = TagTrust.Replaces | TagTrust.Alike };
    }

    // ---- offset faces ----

    /// <summary>
    /// The part with <paramref name="faces"/> (its own) moved by <paramref name="distance"/> along their normals, out of the
    /// material when positive, into it when negative (other CAD systems' Offset Face, a push or pull): the
    /// faces beside them are extended or trimmed along their own surfaces to meet them, and the rest stay where they were. A
    /// round beside a moved face keeps its radius: a boss's wall moved out 1 takes the round at its foot with it, still of the
    /// same radius. Where <c>Offset</c> moves every face of a part, this moves only those given. <c>part.OffsetFaces(faces,
    /// distance)</c> is its shorthand, which throws the failure as a <see cref="ModelingException"/>. The kernel's
    /// <c>OffsetFaces</c> (decision 3599).
    /// </summary>
    /// <returns>
    /// The part (its other solids, where it has several, as they were), or a failure: the kernel's <c>offset.failed</c>, saying
    /// why, where the faces are on more than one of its solids, where a face beside a moved one meets it
    /// tangentially and isn't a round, a moved face closes up, the result isn't one valid solid or isn't what the moved faces
    /// account for, or a round the fillet can't put back; <see cref="ModelingDiagnostics.ForeignSelection"/>
    /// where a face isn't the part's own, carrying it; <c>offset.faces-meet</c> where the moved faces go through or touch a face
    /// they aren't beside, or another solid, naming it and, where that is proved, how far they can move. A round past one face's end, or both,
    /// is put back as the fillet builds it there, with the fillet's warning, <c>fillet.past-face-end</c>; <c>offset.unverified</c>
    /// warns where Kerf couldn't tell whether two faces meet, or whether the moved faces passed over the whole of one that is gone.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="target"/> or <paramref name="faces"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No faces are given, or <paramref name="distance"/> is within 1e-7 of zero or
    /// not a number.</exception>
    public static Result<Part> OffsetFaces(Part target, IEnumerable<Face> faces, double distance) =>
        Failures.Try(() => FacesOffsetOrThrow(target, faces, distance));

    internal static Part FacesOffsetOrThrow(Part target, IEnumerable<Face> faces, double distance)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        var list = Selection(faces, nameof(faces), "face", "to offset");
        // As the kernel's: a distance within 1e-7 of zero moves nothing
        if (!double.IsFinite(distance) || !(Math.Abs(distance) > 1e-7))
            throw new LayerArgumentOutOfRangeException(nameof(distance), distance, "The distance to offset faces by must be a number more than 1e-7 from zero.");
        target.NeedsGeometry("offset faces of");
        using var log = HistoryLog.Open();
        log.Bring(target);
        return (Part)InFrame.Run(FacesOffsetNear, WarningLog.OpenIn, target.Shape, (IReadOnlyList<Face>)[.. list.Select(f => (Face)f)], distance).Object();
    }

    [NearOrigin]
    private static Made FacesOffsetNear(Shape target, IReadOnlyList<Face> faces, double distance)
    {
        var made = TopoUtil.As3D(target).FacesOffsetOrThrow(faces, distance);
        return new Made([made], static s => new Part(s), ModelHistory.Of([made]), CreditRule.Carry, "OffsetFaces")
        {
            Trust = TagTrust.Replaces | TagTrust.Pieces | TagTrust.Alike,
        };
    }

    /// <summary>A 2D offset as a wire: a single-edge offset comes back as its edge.</summary>
    private static Wire AsWire(Shape offset) => offset.IsWire() ? (Wire)offset : WireExtensions.MakeWire([(Edge)offset]);

    // ---- project ----

    /// <summary>
    /// Edges, wires and faces projected onto a workplane, along its normal, in the workplane's local coordinates. As in
    /// build123d's algebra mode, the faces of the projection are kept, so edges and wires alone project to nothing, which is a
    /// failure (<see cref="ModelingDiagnostics.NothingProjected"/>) rather than an empty Curve.
    /// Points are projected with <see cref="ProjectPoints(IEnumerable{Point3D}, Frame3D)"/>.
    /// </summary>
    /// <returns>
    /// A Sketch or Curve when the objects are all 2D or 1D, otherwise a Compound; or a failure,
    /// <see cref="ModelingDiagnostics.NothingProjected"/>, where the objects aren't empty and nothing projects from them (a
    /// solid, or edges and wires alone), rather than an empty result that looks like a projection of nothing.
    /// </returns>
    /// <exception cref="ArgumentException">No objects are given, or one of them is a vertex.</exception>
    public static Result<ModelShape> Project<T>(IEnumerable<T> shapes, Frame3D workplane) where T : struct, IShape => ProjectOf(Shapes(shapes), workplane);

    private static Result<ModelShape> ProjectOf(IEnumerable<Shape> shapes, Frame3D workplane)
    {
        if (shapes is null)
            throw new LayerArgumentException("No object to project");
        // The objects are read inside the step, so a projection of objects carries their warnings (decision 3032; review
        // 2's B1: read before it, the typed overload's objects were kernel shapes there)
        return Failures.Try(() =>
        {
            var objectList = shapes.ToList();
            if (objectList.Any(o => !o.IsDefault && o.IsVertex()))
                throw new LayerArgumentException("Vertices are projected with ProjectPoints");
            return ProjectCore(objectList, workplane);
        });
    }

    private static ModelShape ProjectCore(List<Shape> objectList, Frame3D workplane)
    {
        // Phase 5: in builder mode the workplane defaults to the builder's, BuildLine and BuildSketch keep the projection
        // in their local coordinates, and BuildPart projects its pending objects onto its part (a target)
        if (objectList.Count > 0 && objectList.All(o => o.IsEmpty))
            // Nothing projects to nothing, of the same dimension
            return NothingOf(objectList[0].Dim);

        // The size of the object determines the size of the target projection screen, as the screen is normal to the
        // direction of parallel projection. It lies about the objects, not about the workplane's origin (decision 3651)
        var bounds = TopoUtil.MakeCompoundOf(objectList).BoxWithWarnings(optimal: false);
        var target = ShapeBuilders.PlaneFaceAbout(workplane, bounds.Center, 1.5 * bounds.Diagonal);
        if (target.IsEmpty)
            throw new LayerArgumentException("A target object could not be determined");

        var projectedShapes = new List<Shape>();
        // A sketch or curve holds its faces and edges in a compound: theirs are what project
        var pieces = objectList.Where(o => !TopoUtil.IsNothing(o)).SelectMany(o => o.IsCompound() ? TopoUtil.TopLevelShapes(o) : [o]).ToList();
        foreach (var obj in pieces.Where(o => o.IsFace()).Concat(pieces.Where(o => o.IsEdge() || o.IsWire())))
        {
            // Not normalized: only its side is read, and it is nothing where the object's centre is in the workplane
            var objToScreen = target.Center() - obj.Center();
            var direction = objToScreen.Dot(workplane.ZDirection) < 0 ? -workplane.ZDirection : workplane.ZDirection;
            ShapeList<Face> projection = TopoUtil.Typed(obj) switch
            {
                Face face => face.ProjectToShape(target, direction).Faces(),
                Edge edge => edge.ProjectToShape(target, direction).Faces(),
                _ => ((Wire)obj).ProjectToShape(target, direction).Faces(),
            };
            projectedShapes.AddRange(projection.Select(f => (Shape)f));
        }

        // Something given that projects to nothing would look like a projection of nothing: said, with what was given
        if (projectedShapes.Count == 0 && objectList.Any(o => !TopoUtil.IsNothing(o)))
            throw Failures.Expected(ModelingDiagnostics.NothingProjected,
                "Nothing projects from what was given: only faces project to something, and these are "
                + string.Join(", ", objectList.Where(o => !TopoUtil.IsNothing(o)).Select(o => TopoUtil.KindName(o)).Distinct())
                + ". Project a part's or a sketch's faces.",
                shapes: [.. objectList.Where(o => !TopoUtil.IsNothing(o))]);
        var result = TopoUtil.MakeCompoundOf(projectedShapes);
        if (objectList.All(o => o.Dim == 2))
            return new Sketch(result);
        if (objectList.All(o => o.Dim == 1))
            return new Curve(result);
        return new Assembly(result);
    }

    /// <summary>
    /// Points projected onto a workplane along its normal, in the workplane's local coordinates (build123d's
    /// <c>project</c> of points, which returns a list of vectors).
    /// </summary>
    public static IReadOnlyList<Point3D> ProjectPoints(IEnumerable<Point3D> points, Frame3D workplane)
    {
        var projectedPoints = new List<Point3D>();
        foreach (var pnt in points)
        {
            var local = workplane.ToLocalCoordinates(pnt);
            projectedPoints.Add(new Point3D(local.X, local.Y, 0));
        }
        return projectedPoints;
    }

    /// <inheritdoc cref="ProjectPoints(IEnumerable{Point3D}, Frame3D)"/>
    public static IReadOnlyList<Point3D> ProjectPoints(IEnumerable<Vertex> points, Frame3D workplane) =>
        ProjectPoints(points.Select(p => p.Point), workplane);

    /// <inheritdoc cref="ProjectPoints(IEnumerable{Point3D}, Frame3D)"/>
    public static IReadOnlyList<Point3D> ProjectPoints(Point3D point, Frame3D workplane) => ProjectPoints([point], workplane);

    /// <inheritdoc cref="ProjectPoints(IEnumerable{Point3D}, Frame3D)"/>
    public static IReadOnlyList<Point3D> ProjectPoints(Vertex point, Frame3D workplane) => ProjectPoints([point.Point], workplane);

    // ---- scale ----

    /// <summary>
    /// The objects scaled by a factor, about <paramref name="center"/> or, by default, each object's placement. A compound
    /// of one object is unwrapped one level (build123d's <c>unwrap(fully=False)</c>).
    /// </summary>
    /// <returns>A Part, Sketch or Curve when the objects are all 3D, 2D or 1D; otherwise a Compound.</returns>
    /// <exception cref="ArgumentException">No objects are given.</exception>
    public static ModelShape Scale<T>(IEnumerable<T> shapes, double by, Point3D? center = null) where T : struct, IShape =>
        Failures.Step(() => ScaleOf(Shapes(shapes), by, center));

    /// <summary>
    /// The objects scaled by a factor along each axis, about <paramref name="center"/> or, by default, each object's
    /// placement. Scaling unevenly may change the type of the geometry (a line or circle to a B-spline).
    /// </summary>
    /// <inheritdoc cref="Scale{T}(IEnumerable{T}, double, Point3D?)"/>
    public static ModelShape Scale<T>(IEnumerable<T> shapes, Vector3D by, Point3D? center = null) where T : struct, IShape =>
        Failures.Step(() => ScaleOf(Shapes(shapes), by, center));

    private static ModelShape ScaleOf(IEnumerable<Shape> shapes, double by, Point3D? center) => ScaleCore(shapes, o => o.ScaledBy(by, center));

    private static ModelShape ScaleOf(IEnumerable<Shape> shapes, Vector3D by, Point3D? center) => ScaleCore(shapes, o => o.Scaled(by, center));

    private static ModelShape ScaleCore(IEnumerable<Shape> objects, Func<Shape, Shape> scale)
    {
        // Phase 5: in builder mode the objects default to the builder's object, and the result replaces it by default
        if (objects is null)
            throw new LayerArgumentNullException(nameof(objects));
        var objectList = objects.ToList();
        return OfInputDimension(objectList, objectList.Select(scale)).Unwrapped();
    }

    // ---- split ----

    /// <summary>
    /// The objects split by a plane, keeping the pieces on top of it, beneath it, or both.
    /// </summary>
    /// <returns>
    /// A Part, Sketch or Curve when the objects are all 3D, 2D or 1D, otherwise a Compound; or a failure where the split
    /// can't be made, with the kernel's code. An object wholly on one side of the plane is kept whole on that side (or
    /// nothing is kept of it on the other). Pieces that aren't the solids divided fail with <c>kerf.invalid-result</c>,
    /// whichever side is kept: a solid's pieces whose volumes don't sum to its, one inside out, or one the plane passes
    /// through (kernel decision 3344). A plane within a few tolerances of a seam of a curved face (a torus's,
    /// a cone's, a revolved spline's) can make such pieces.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
    public static Result<ModelShape> Split<T>(IEnumerable<T> shapes, Frame3D plane, Keep keep = Keep.Top) where T : struct, IShape =>
        SplitOf(Shapes(shapes), plane, keep);

    private static Result<ModelShape> SplitOf(IEnumerable<Shape> shapes, Frame3D plane, Keep keep)
    {
        LayerArgumentNullException.ThrowIfNull(shapes);
        return Failures.Try(() => SplitCore(shapes, keep, null, o => o.Split(plane, keep), o => o.SplitBoth(plane)));
    }

    /// <summary>The objects split by a face or shell, keeping the pieces on top of it, beneath it, or both.</summary>
    /// <remarks>
    /// "Top" is the side a face's normal points to: the same face reversed swaps top and bottom. A piece's side is read from
    /// its own faces on the splitter (decision 3358), so it is the side of the face that cut it off however the
    /// splitter folds elsewhere, and a closed splitter (a sphere's face) has its inside beneath its outward normal. A piece
    /// against the splitter from both sides (a sheet twisted through the solid, a shell whose faces' normals disagree) is on
    /// neither: <see cref="Keep.Top"/>, <see cref="Keep.Bottom"/> and <see cref="Keep.Both"/> fail with
    /// <see cref="ModelingDiagnostics.SplitNoSide"/>, and <see cref="Keep.All"/> returns it after those with sides, with that
    /// warning; a piece against a splitter face whose way round couldn't be told (no point found inside its face on the
    /// splitter) likewise, with <see cref="ModelingDiagnostics.SplitSideUnknown"/>. <see cref="Keep.All"/> needs no sides: it returns every piece of each solid the splitter divides (those on top,
    /// then those beneath, then any on neither side), once they are valid and their volumes sum to the solid's.
    /// </remarks>
    /// <returns>
    /// As the plane's form, judged solid by solid (a part and a list of the same solids give one answer). Where the face or
    /// shell doesn't divide a solid: for a planar splitter, a solid lying wholly on one side of its plane (touching it
    /// included) is kept whole, or left out, by that side, with the warning <see cref="ModelingDiagnostics.NotSplit"/> naming
    /// both, and one the plane passes through (the face too small, or beside it) fails with
    /// <see cref="ModelingDiagnostics.NotSplit"/>, as there is no side of it to keep; a curved splitter must divide every solid
    /// it's given, and fails with <see cref="ModelingDiagnostics.NotSplit"/> where it doesn't, as the sides of its surface
    /// can't be told reliably. Where it divides a solid but every piece is judged to lie on one side of it (a guard: the
    /// pieces' faces on the splitter face both ways), <see cref="Keep.Top"/>, <see cref="Keep.Bottom"/> and
    /// <see cref="Keep.Both"/> fail with <see cref="ModelingDiagnostics.NotSplit"/>, and <see cref="Keep.All"/> returns the
    /// pieces. Pieces that aren't valid, or whose volumes (areas, lengths) don't sum to the solid's, fail with
    /// <c>kerf.invalid-result</c>, whichever side is kept; so do a solid's pieces one inside out, or one across a plane face of
    /// the splitter that covers it (kernel decision 3344).
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="shapes"/> or <paramref name="tool"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="keep"/> is <see cref="Keep.Inside"/> or <see cref="Keep.Outside"/>,
    /// which aren't sides of a split, as for a plane.</exception>
    public static Result<ModelShape> Split<T>(IEnumerable<T> shapes, IShape2D tool, Keep keep = Keep.Top) where T : struct, IShape =>
        SplitOf(Shapes(shapes), tool, keep);

    private static Result<ModelShape> SplitOf(IEnumerable<Shape> shapes, IShape2D tool, Keep keep)
    {
        LayerArgumentNullException.ThrowIfNull(shapes);
        LayerArgumentNullException.ThrowIfNull(tool);
        // As the plane's form refuses them: never every piece, as if Keep.All had been asked
        if (keep is Keep.Inside or Keep.Outside)
            throw new LayerArgumentException($"{keep} is invalid: a split keeps Top, Bottom, Both or All.", nameof(keep));
        return Failures.Try(() => SplitCore(shapes, keep, tool.AsShape(), o => o.Split(tool.AsShape(), keep),
                                                        o => o.SplitBoth(tool.AsShape())));
    }

    private static ModelShape SplitCore(IEnumerable<Shape> objects, Keep keep, Shape? splitter, Func<Shape, ShapeList<Shape>> split,
                                      Func<Shape, (ShapeList<Shape> Top, ShapeList<Shape> Bottom)> splitBoth)
    {
        // Phase 5: in builder mode the objects default to the builder's object and the result replaces it by default;
        // BuildSheet splits faces of its sheet
        var objectList = objects.ToList();
        var newObjects = new List<Shape>();
        foreach (var obj in objectList)
        {
            if (splitter is { } by && !TopoUtil.IsNothing(obj))
            {
                // A face or shell is judged by what the split did, solid by solid (each top-level shape of the object), so a
                // part and a list of the same solids give one answer: a piece it divides is split as asked. One it doesn't
                // divide has no side to keep where the splitter's surface passes through it, or where the splitter is curved
                // (whose surface's sides can't be told reliably): that fails, never dropped or kept as if split. One wholly on a
                // side of a planar splitter's plane (touching it included) is kept whole, or left out, by that side, with a
                // warning that nothing was cut
                var planar = ShapeExtensions.PlaneOf(by);
                var pieces = TopoUtil.TopLevelShapes(TopoUtil.Downcast(obj));
                for (int n = 0; n < pieces.Count; n++)
                {
                    var piece = pieces[n];
                    // The solid named by where it is, as a maker finds it ("the solid at (30, 0, 0) of the part"): the order of a
                    // part's solids follows how they were built, not anything a maker sees
                    var what = pieces.Count == 1 ? ObjectWord(obj)
                        : $"the {TopoUtil.KindName(piece).ToLowerInvariant()} at {Point(piece.BoxWithWarnings().Center)} of {ObjectWord(obj)}";
                    // Sorted by the pieces' own faces on the splitter (decision 3358); a piece against it from both sides
                    // is on neither
                    var sorted = piece.SplitSorted(by);
                    var (top, bottom) = (sorted.Top, sorted.Bottom);
                    int count = sorted.Pieces.Count;
                    // Every piece needs no sides: all the kernel's pieces, top then bottom as before where the sides were told and then
                    // any on neither side, with a warning saying so, once they're proved to be the solid's (decision 3087)
                    if (keep == Keep.All && count > 1)
                    {
                        ShapeList<Shape> all = [.. top, .. bottom, .. sorted.Unsided.Select(u => u.Piece)];
                        WholeOf(piece, all, what, by);
                        // And not across a plane face of the splitter that covers them (kernel decision 3344)
                        sorted.ThrowIfWrong();
                        foreach (var unsided in sorted.Unsided)
                            WarningLog.Raise(Diagnostic.Warning(unsided.Code, unsided.Message(what)).WithShapes(unsided.Shapes(piece, by)));
                        newObjects.AddRange(all);
                        continue;
                    }
                    // Divided, with a piece on neither side: which pieces to keep can't be told
                    if (count > 1 && sorted.Unsided.Count > 0)
                        throw ShapeExtensions.NoSide(sorted.Unsided[0], what, by, piece);
                    // Divided, but with every piece on one side: the pieces' faces on the splitter face both ways wherever it
                    // divides a solid, so this is a guard, never a guess
                    if (count > 1 && (top.Count == 0 || bottom.Count == 0))
                        throw Failures.Expected(ModelingDiagnostics.NotSplit,
                            $"The face or shell to split by divides {what} into {count} pieces, but which side of it each lies on can't be told: every piece is judged to lie on one side. Keep.All returns the pieces; or split by a plane or an open face.",
                            shapes: [piece, by]);
                    // Divided and sorted: the pieces are proved the solid's, as Keep.All's are, whichever side is kept, so a
                    // piece that isn't valid or a part of the solid lost fails rather than being kept or left out unseen
                    // (decision 3356)
                    if (count > 1)
                        WholeOf(piece, [.. top, .. bottom], what, by);
                    sorted.ThrowIfWrong();
                    if (count <= 1)
                    {
                        if (planar is not { } plane || ShapeExtensions.PlaneDivides(piece, plane))
                            throw Failures.Expected(ModelingDiagnostics.NotSplit,
                                planar is null
                                    ? $"The curved face or shell to split by doesn't divide {what}, so there is no side of it to keep: a curved splitter must cut right through each solid it's given."
                                    : $"The face or shell to split by meets {what} but doesn't divide it, so there is no side of it to keep: make the splitter reach right across, or split by a plane.",
                                shapes: [piece, by]);
                        // On neither side of a planar splitter whose faces' normals disagree: no side to keep it by
                        if (sorted.Unsided.Count > 0)
                            throw ShapeExtensions.NoSide(sorted.Unsided[0], what, by, piece);
                        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.NotSplit,
                            $"The face or shell to split by doesn't reach {what}, so nothing of it was cut: it is kept whole on the side of the splitter's plane it lies on, or left out if that's the side not kept.")
                            .WithShapes([piece, by]));
                    }
                    newObjects.AddRange(keep switch
                    {
                        Keep.Bottom => bottom,
                        Keep.Top => top,
                        _ => [.. top, .. bottom],
                    });
                }
                continue;
            }
            // A side with nothing on it adds nothing
            if (keep == Keep.Both)
            {
                var (top, bottom) = splitBoth(obj);
                newObjects.AddRange(top);
                newObjects.AddRange(bottom);
            }
            else
                newObjects.AddRange(split(obj));
        }
        return OfInputDimension(objectList, newObjects);
    }

    // The pieces a splitter divided a solid into, proved to be all of it: each valid, and their volumes (areas, lengths) summing to
    // the solid's, to a part in a hundred thousand, as a Boolean's are measured (decision 3087). Otherwise a failure
    private static void WholeOf(Shape piece, ShapeList<Shape> pieces, string what, Shape by)
    {
        var broken = pieces.Where(p => !p.IsValid).ToList();
        if (broken.Count > 0)
            throw Failures.Expected(DiagnosticCode.InvalidResult,
                $"The face or shell to split by divides {what}, but a piece of it isn't valid, so the pieces can't be returned.",
                shapes: [piece, broken[0], by]);
        double Measure(Shape shape) => TopoUtil.Dim(piece) switch
        {
            3 => shape.Volume,
            2 => shape.Area,
            _ => Kerf.Measurement.MeasureOperations.IntegrateLength(shape.AsShape()).ValueOrFailure(),
        };
        double whole = Measure(piece);
        double[] each = [.. pieces.Select(Measure)];
        double sum = each.Sum();
        // A piece inside out came from a solid given inside out: its pieces sum to its negative volume (decision 3410)
        if (TopoUtil.Dim(piece) == 3 && (whole < 0 || each.Any(v => v < 0)))
            throw Failures.Expected(DiagnosticCode.InvalidInput,
                string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The face or shell to split by divides {what}, but it is inside out: it or a piece of it measures {Math.Min(whole, each.Min()):G6}, a negative volume, as only a solid whose faces face inwards gives. Reverse it (Reversed()) so its faces face outwards, then split it."),
                shapes: [piece, by]);
        if (!(Math.Abs(sum - whole) <= 1e-5 * Math.Abs(whole)))
            throw Failures.Expected(DiagnosticCode.InvalidResult,
                string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The face or shell to split by divides {what}, but its pieces measure {sum:G9} together where it measures {whole:G9}, so they aren't all of it."),
                shapes: [piece, by]);
    }

    // "the part", "the sketch", "the curve": an object by its dimension, as a caller names it
    private static string ObjectWord(Shape obj) => TopoUtil.Dim(obj) switch
    {
        3 => "the part",
        2 => "the sketch",
        1 => "the curve",
        _ => $"the {TopoUtil.KindName(obj).ToLowerInvariant()}",
    };

    // ---- sweep ----

    /// <summary>
    /// Sections swept along a path. Faces (and the faces of sketches and solids) sweep into solids, returned as a Part;
    /// edges and wires sweep into faces, returned in a Sketch that holds each section's faces as a shell. With
    /// <see cref="ModelSweepOptions.Multisection"/> the faces are the sections of one solid along the whole path, their holes swept with
    /// them.
    /// What the sweep will meet is measured before it is built (kernel decisions 3383 to 3387), and returned with it:
    /// a sweep that would be wrong is refused, not built.
    /// </summary>
    /// <param name="sections">The cross sections.</param>
    /// <param name="path">The path to follow: an edge, wire, curve or helix.</param>
    /// <param name="options">One solid through all sections, the frame, the corners, and the clean.</param>
    /// <returns>
    /// The swept shape, a Part for face sections, otherwise a Sketch, with its <see cref="SweepReport"/>; or a failure:
    /// <see cref="ModelingDiagnostics.NoFaces"/> when the sections have neither faces nor edges but aren't all empty (a
    /// sketch of points), carrying what they have; <see cref="ModelingDiagnostics.SweepCorner"/> at a corner of the path
    /// with corners refused (the default) or one that turns it back on itself;
    /// <see cref="ModelingDiagnostics.SweepCornerTooTight"/> where two corners' trims overlap along an edge;
    /// <see cref="ModelingDiagnostics.SweepTooTight"/> where the section reaches past a bend's centre, or that it doesn't
    /// couldn't be proved; <see cref="ModelingDiagnostics.SweepUpAlongPath"/> where an up direction runs along the path;
    /// <see cref="ModelingDiagnostics.SweepHolesDiffer"/> and <see cref="ModelingDiagnostics.SweepHolesAmbiguous"/> where the
    /// holes of several sections don't match; the
    /// kernel's <c>construction.sweep-folds</c> where the path comes back through the sweep.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="path"/> is null.</exception>
    /// <exception cref="ArgumentException">The path is empty, or there are no sections.</exception>
    public static Result<Swept<ModelShape>> Sweep<T>(IEnumerable<T> sections, IShape1D path, ModelSweepOptions? options = null) where T : struct, IShape =>
        Failures.Try(() => SweepOrThrow(Shapes(sections), path, options));

    internal static Swept<ModelShape> SweepOrThrow(IEnumerable<Shape> sections, IShape1D path, ModelSweepOptions? options, IEnumerable<IShape>? given = null)
    {
        LayerArgumentNullException.ThrowIfNull(path);
        if (path.AsShape().IsEmpty)
            throw new LayerArgumentException("Can't sweep along an empty path.", nameof(path));
        return SweepCore(sections, TopoUtil.AsWire(path), options ?? ModelSweepOptions.Default, given);
    }

    /// <summary>Sections swept along a path of edges, which must join into a wire.</summary>
    /// <inheritdoc cref="Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/>
    /// <exception cref="ArgumentException">There are no sections, or no edges of a path.</exception>
    /// <returns>As the other forms, or a failure, <see cref="ModelingDiagnostics.PathNotJoined"/>, where the path's edges don't
    /// join into a wire, carrying them.</returns>
    public static Result<Swept<ModelShape>> Sweep<T>(IEnumerable<T> sections, IEnumerable<Edge> path, ModelSweepOptions? options = null) where T : struct, IShape =>
        Failures.Try(() => SweepOrThrow(Shapes(sections), path, options));

    internal static Swept<ModelShape> SweepOrThrow(IEnumerable<Shape> sections, IEnumerable<Edge> path, ModelSweepOptions? options, IEnumerable<IShape>? given = null)
    {
        // No edges is no path, refused before anything is built (decision 3034), as an empty path shape is; edges that don't
        // join fail in Wire.Make with modeling.path-not-joined, as for every operation that joins edges
        List<Edge> edges = [.. path];
        if (edges.Count == 0 || edges.All(e => e.IsEmpty))
            throw new LayerArgumentException("Can't sweep along an empty path: no edges were given.", nameof(path));
        return SweepCore(sections, WireExtensions.MakeWireOrEmpty(edges), options ?? ModelSweepOptions.Default, given);
    }

    /// <summary>
    /// One solid through the sections <paramref name="sections"/>, faces and a point at either end, their holes swept as the
    /// outlines are, each through its partners, and taken away (kernel decision 3664); what it does between its sections and
    /// past them is said first. <paramref name="measure"/> is the outlines' own measure, where it was made of all of them.
    /// </summary>
    /// <remarks>Circles are turned to pair without a twist (kernel decision 3660). Where that sweep can't be built, they are
    /// swept as given, measured so too: what is said, and what keeps apart, is what was built.</remarks>
    private static Shape SweepThrough(IReadOnlyList<Shape> sections, Wire path, SweepOptions kernel, Vector3D? up, ModelSweepOptions options, SweepMeasure? measure)
    {
        ModelingException failed;
        using (var turned = WarningLog.Trying())
        {
            bool building = false;
            try
            {
                var made = SweepThrough(sections, path, kernel with { TurnCircles = true }, up, options, measure, out building);
                turned.Stands();
                return made;
            }
            catch (ModelingException e) when (building && sections.Any(Round))
            {
                failed = e;
            }
            catch
            {
                turned.Stands();
                throw;
            }
        }

        try
        {
            return SweepThrough(sections, path, kernel with { TurnCircles = false }, up, options, null, out _);
        }
        catch (ModelingException)
        {
            System.Runtime.ExceptionServices.ExceptionDispatchInfo.Throw(failed);
            throw;
        }

        static bool Round(Shape section) => !section.IsVertex() && section.Faces().SelectMany(f => f.Wires()).Any(w => w.Edges().All(e => e.GeometryKind == GeometryKind.Circle));
    }

    // Building is whether it got as far as building what it had measured
    private static Shape SweepThrough(IReadOnlyList<Shape> sections, Wire path, SweepOptions kernel, Vector3D? up, ModelSweepOptions options, SweepMeasure? measure,
                                      out bool building)
    {
        building = false;
        SweepMeasure Of(IReadOnlyList<Shape> wires) => Failures.Get(Sweeps.Measure(wires, path, kernel), () => "sweep");
        List<Shape> outlines = [.. sections.Select(s => s.IsVertex() ? s : ((Face)s).OuterWire().ValueOrFailure())];
        var chains = SweepThroughChecks.HoleChains(sections, path, kernel);
        measure ??= Of(outlines);
        // Circles as given stray by their seams' turn, two or more of them
        bool AsGiven(IEnumerable<Shape> wires) => kernel.TurnCircles == false && wires.Count(w => !w.IsVertex() && w.Edges().All(e => e.GeometryKind == GeometryKind.Circle)) > 1;
        SweepThroughChecks.Say(measure, options, asGiven: AsGiven(outlines));
        var holes = chains.Select(c => Of([.. c.Select(w => (Shape)w)])).ToList();
        for (int h = 0; h < holes.Count; h++)
            SweepThroughChecks.Say(holes[h], options, $"hole {h + 1}", AsGiven(chains[h].Select(w => (Shape)w)));
        if (chains.Count == 0)
        {
            building = true;
            return SolidExtensions.SweepMultiCore(outlines, path, kernel, up).Shape;
        }
        // Refused here where the holes run into each other or out through the side, before anything is built
        double apart = SweepThroughChecks.KeepApart(measure, holes, path.IsClosed, kernel.Tolerance);
        // The section the sweep starts at, whose edges its start is bounded by; -1 for one made where a closed path closes
        int first = measure.Through is { Spans: [var span, ..] } ? span.First : -1;
        building = true;
        return SolidExtensions.WithHoles([.. chains.Prepend([.. outlines.OfType<Shape>().Where(o => o.IsWire()).Select(o => (Wire)o)])
                                             .Select(c => (SolidExtensions.SweepMultiCore(c.Select(w => (Shape)w), path, kernel, up), first < 0 ? null : (Wire?)c[first]))],
                                         path, apart, kernel.Tolerance);
    }

    // The first corner the report has where either edge meeting it is curved, or null
    private static int? CurvedMiter(Wire path, SweepReport report)
    {
        var edges = path.Edges().ToList();
        foreach (var corner in report.Corners)
        {
            var before = edges[corner.Join % edges.Count];
            var after = edges[(corner.Join + 1) % edges.Count];
            if (before.GeometryKind != GeometryKind.Line || after.GeometryKind != GeometryKind.Line)
                return corner.Join;
        }

        return null;
    }

    // Along the path as given, or cut at the corners inside its edges (kernel decision 84606): what is said then names the
    // edges given. A corner is sharp or slight (PathCorners.Smoothed, or Overlooked where corners are to be refused). A sharp one is
    // always cut. The slight ones of a path are all cut or all swept through, as a path without corners is, whichever is tried
    // first, and the other way where that fails: so a sweep that comes out with them swept through is never refused.
    //  - Cut first: where all lie between straight legs, cutting is quick and smoothing them over would show (PathCorners.CutFirst)
    //  - Swept through first: any other, and all where corners are to be refused, when the second try only says which. Where the path
    //    has a sharp corner too there is no second try: it is mostly the sharp one that failed, and with the slight ones cut as well
    //    none of 8 came out, for 4 times the time. Rarely one would: a mitred tube along arc, line, arc, line turning by 0.372, 43.8
    //    and 1.76 degrees
    // Some cut and some swept through is not tried: the legs beside a corner swept through are fitted, and cutting those takes 10
    // times as long and often fails. The kernel says how far a corner swept through is smoothed
    private static Swept<ModelShape> SweepCore(IEnumerable<Shape> sections, Wire pathWire, ModelSweepOptions options, IEnumerable<IShape>? given = null)
    {
        var inside = PathCorners.Of(pathWire);
        if (inside.IsEmpty)
            return SweepAlong(sections, pathWire, options, given);
        List<Shape> own = [.. sections];
        bool refuse = options.Corners == SweepCorners.Refuse;
        var slight = refuse ? PathCorners.Overlooked : PathCorners.Smoothed;
        bool cutFirst = !refuse && inside.All(c => c.Straight || c.Turn > slight) && PathCorners.CutFirst(own, pathWire, [.. inside.Select(c => c.Turn)], options.Corners, options.Tolerance);
        Func<(Angle Turn, bool Straight), bool> through = c => c.Turn > slight, every = _ => true;
        Func<(Angle Turn, bool Straight), bool>[] tries = cutFirst ? [every, through]
            : !refuse && inside.Any(through) ? [through] : [through, every];
        ModelingException? failed = null;
        var tried = new HashSet<int>();
        foreach (var asked in tries)
        {
            // As many corners cut is the same corners cut
            int cuts = inside.Count(asked);
            if (!tried.Add(cuts))
                continue;
            var cut = PathCorners.Split(pathWire, asked);
            using var attempt = WarningLog.Trying();
            try
            {
                var swept = SweepAlong(own, cut?.Path ?? pathWire, options, given);
                attempt.Stands();
                return cut is null ? swept : swept with { Report = cut.Named(swept.Report) };
            }
            catch (ModelingException e)
            {
                // The path cut at every corner says best what is wrong
                if (cuts == inside.Length || failed is null && cut is not null)
                    failed = cut!.Named(e);
            }
        }

        throw failed!;
    }

    private static Swept<ModelShape> SweepAlong(IEnumerable<Shape> sections, Wire pathWire, ModelSweepOptions options, IEnumerable<IShape>? given)
    {
        using var log = HistoryLog.Open();
        if (given is not null)
            log.Bring(given);
        var (multisection, clean) = (options.Multisection, options.Clean);
        var sectionList = sections?.ToList() ?? [];
        if (sectionList.Count > 0 && sectionList.All(s => s.IsEmpty))
            // Nothing swept along anything is nothing, one dimension up
            return new Swept<ModelShape>(NothingOf((sectionList[0].Dim ?? 0) + 1), SweepChecks.Nothing(options));
        if (sectionList.Count == 0)
            throw new LayerArgumentException("No sections provided");

        var edgeList = new List<Edge>();
        var faceList = new List<Face>();
        foreach (var sec in sectionList)
        {
            if (sec.Dim == 1)
                edgeList.AddRange(sec.Edges());
            else
                faceList.AddRange(sec.Faces());
        }

        // Sections that are something but have no faces or edges (points) would sweep to nothing
        if (faceList.Count == 0 && edgeList.Count == 0)
            throw Failures.NoFaces("sweep", sectionList, "no faces or curves were given");
        // A point section is the tip of a multi-section sweep of faces, at its start or end (kernel decision 3650); it was
        // dropped without a word, so a face and a point swept a cylinder where the cone was asked (785.4 for 261.8)
        bool tips = sectionList.Any(s => s.IsVertex());
        if (tips && (!multisection || edgeList.Count > 0 || sectionList.Skip(1).SkipLast(1).Any(s => s.IsVertex())))
            throw new LayerArgumentException("A point section can only be the first or last section of a multi-section sweep of "
                                             + "faces (Multisection = true): it is the sweep's tip.", nameof(sections));

        // Measured first, refused where it would be wrong (kernel decisions 3383 to 3385): what each section sweeps out
        // lies within the outer wires' and the curves' reach
        Vector3D? up = options.Frame is ModelSweepFrame.UpFrame u ? u.Direction : null;
        List<Shape> measured = [.. faceList.Select(f => (Shape)f.OuterWire().ValueOrFailure()), .. edgeList.Select(e => (Shape)WireExtensions.MakeWire([e]))];
        double reach = 0;
        SweepMeasure? measure = null;
        var report = Failures.Doing(() => "sweep", () => SweepChecks.Measured(measured, pathWire, options, SweepChecks.KernelOptions(options, true), out reach, out measure));
        // Fitted as closely for their size as sections of size 1 are (review 1, M1), or saying not
        var (part, extent) = ToleranceSizes.Of([.. measured, pathWire]);
        var (kernel, applied) = SweepChecks.Fitted(SweepChecks.KernelOptions(options, true), reach, part, extent,
            SweepChecks.Exact(pathWire, [.. faceList.SelectMany(f => f.Edges()), .. edgeList], options), options.Tolerance);
        report = report with { AppliedTolerance = applied };
        // A section drawn off square to the path's start sweeps less than itself, which nothing said (decision 3675)
        SweepChecks.Tilts(report, options, measured.Count, multisection ? default : QuietChecks.StartSquare(faceList, pathWire, options));

        // Sweep to create solids
        var newSolids = new List<Shape>();
        if (faceList.Count > 0)
        {
            try
            {
                if (multisection && (faceList.Count > 1 || tips))
                    newSolids.Add(Failures.Doing(() => "multi-section sweep", () => SweepThrough(
                        tips ? [.. sectionList.SelectMany(s => s.IsVertex() ? [s] : s.Faces().Select(f => (Shape)f))] : [.. faceList],
                        pathWire, kernel, up, options, tips || edgeList.Count > 0 ? null : measure)));
                else
                    newSolids.AddRange(faceList.Select(face => SolidExtensions.SweepCore(face.OuterWire().ValueOrFailure(), face.InnerWires(), pathWire, kernel, up, face)));
            }
            catch (ModelingException e) when (options.Corners == SweepCorners.Mitered && CurvedMiter(pathWire, report) is { } join)
            {
                // A mitered corner meeting a curved edge: OCCT extends the curve's tube past the corner and cuts it by the
                // miter plane, which often leaves a solid it can't orient or one crossing itself (review 1's line to an arc)
                string advice = $" The mitered corner at join {join} meets a curved edge, where the miter often can't be built: use SweepCorners.Round there, or end the curve with a straight piece at the corner.";
                throw Failures.Failed([.. e.Diagnostics.Select(d => d.IsError ? d with { Message = d.Message + advice } : d)], e);
            }
        }

        // Sweep to create faces, kept together in the shell each section sweeps out
        var newShells = new List<Shape>();
        if (edgeList.Count > 0)
            foreach (var sec in sectionList)
                newShells.Add(ShapeBuilders.SweptShell(sec, pathWire, kernel with { MakeSolid = false }));

        if (clean)
        {
            newSolids = [.. newSolids.Select(ShapeBuilders.CleanKeepingValid)];
        }

        // Everything a sweep makes is its own, whatever its record says: the sections are consumed
        if (newSolids.Count > 0)
        {
            // A face swept is the cap at the start of its solid, its edges and vertices that cap's (decision 2763): a record
            // that doesn't say where one went would call its copy new, so it is dropped and Select.New says it doesn't know.
            // A multi-section sweep and a sweep of curves record nothing, so are unknown too
            var record = multisection || edgeList.Count > 0 ? null : Recorded(faceList.Select(f => (Shape)f), newSolids);
            ModelHistory? partial = null;
            if (record is not null && !record.KeepsAllOf(faceList.Select(f => (Shape)f), TopoUtil.MakeCompound(newSolids), everyPiece: true))
                (record, partial) = (null, record);
            return new Swept<ModelShape>(new Part(newSolids).MadeBy(record, CreditRule.ConsumeAll, "Sweep", partial: partial), report);
        }
        return new Swept<ModelShape>(new Sketch(newShells).MadeBy(null, CreditRule.ConsumeAll, "Sweep"), report);
    }
}
