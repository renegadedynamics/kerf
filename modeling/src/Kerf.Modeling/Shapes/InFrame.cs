using System.Collections.Immutable;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// The one gate through which the layer's operations work near the origin on parts placed far from it (the kernel's
/// <see cref="LocalFrame"/>, which holds the rule of when, and how far): Booleans, splits, cleans, offsets, hollows, extrusions,
/// revolutions, ribs, chamfers and fillets.
/// </summary>
/// <remarks>
/// <para>
/// An operation's work is a static method marked <see cref="NearOriginAttribute"/>, run by <see cref="Run{TA, TMade}(Func{TA, TMade}, WarningsScope, TA)"/>
/// with everything it was given. The method can hold on to nothing but its arguments, and each argument goes through
/// <see cref="Moved"/>, which moves a place, passes on what holds none, and throws at a type it doesn't know: so a point, a
/// plane or a target left behind, which would give a wrong shape without a word, can't be written by leaving something out.
/// <c>InFrameTests</c> lists the operations and what each argument is.
/// </para>
/// <para>
/// What it makes is moved back, with the records of how it was made, its warnings, the figures it stated, and a failure's
/// shapes, each with the placement it would have had if the work had been done where the parts are
/// (<see cref="LocalFrame.MovedBack(Shape)"/>). A face the operation left alone is the same face. Points in messages are written
/// where they are outside the frame (<see cref="Formatting.Point(Point3D)"/>). What concerns the objects, their lineage, tags
/// and assurance, is worked out by the operation round this, where the part is.
/// </para>
/// </remarks>
internal static class InFrame
{
    internal static TMade Run<TA, TMade>(Func<TA, TMade> work, WarningsScope warnings, TA a) =>
        FrameFor(work, a) is { } f ? Within(f, warnings, () => work(In(a, f))) : work(a);

    internal static TMade Run<TA, TB, TMade>(Func<TA, TB, TMade> work, WarningsScope warnings, TA a, TB b) =>
        FrameFor(work, a, b) is { } f ? Within(f, warnings, () => work(In(a, f), In(b, f))) : work(a, b);

    internal static TMade Run<TA, TB, TC, TMade>(Func<TA, TB, TC, TMade> work, WarningsScope warnings, TA a, TB b, TC c) =>
        FrameFor(work, a, b, c) is { } f ? Within(f, warnings, () => work(In(a, f), In(b, f), In(c, f))) : work(a, b, c);

    internal static TMade Run<TA, TB, TC, TD, TMade>(Func<TA, TB, TC, TD, TMade> work, WarningsScope warnings, TA a, TB b, TC c, TD d) =>
        FrameFor(work, a, b, c, d) is { } f ? Within(f, warnings, () => work(In(a, f), In(b, f), In(c, f), In(d, f))) : work(a, b, c, d);

    internal static TMade Run<TA, TB, TC, TD, TE, TMade>(Func<TA, TB, TC, TD, TE, TMade> work, WarningsScope warnings, TA a, TB b, TC c, TD d, TE e) =>
        FrameFor(work, a, b, c, d, e) is { } f ? Within(f, warnings, () => work(In(a, f), In(b, f), In(c, f), In(d, f), In(e, f))) : work(a, b, c, d, e);

    internal static TMade Run<TA, TB, TC, TD, TE, TF, TMade>(Func<TA, TB, TC, TD, TE, TF, TMade> work, WarningsScope warnings, TA a, TB b, TC c, TD d, TE e, TF g) =>
        FrameFor(work, a, b, c, d, e, g) is { } f ? Within(f, warnings, () => work(In(a, f), In(b, f), In(c, f), In(d, f), In(e, f), In(g, f)))
                                            : work(a, b, c, d, e, g);

    internal static TMade Run<TA, TB, TC, TD, TE, TF, TG, TMade>(Func<TA, TB, TC, TD, TE, TF, TG, TMade> work, WarningsScope warnings, TA a, TB b, TC c, TD d, TE e, TF g, TG h) =>
        FrameFor(work, a, b, c, d, e, g, h) is { } f ? Within(f, warnings, () => work(In(a, f), In(b, f), In(c, f), In(d, f), In(e, f), In(g, f), In(h, f)))
                                               : work(a, b, c, d, e, g, h);

    // The frame for the shapes among the arguments, all of them together; null to work where they are
    private static LocalFrame? FrameFor(Delegate work, params ReadOnlySpan<object?> arguments)
    {
        // A lambda's delegate has a target, where a place it captured would stay behind; a static method's has none
        if (work.Target is not null)
            throw new LayerFaultException("The work of an operation that runs near the origin has to be a static method, which can hold on to no place but those it is given (InFrame.Run).");
        var shapes = new List<Shape>();
        foreach (var argument in arguments)
            AddShapes(argument, shapes);
        return LocalFrame.For(shapes);
    }

    private static T In<T>(T argument, LocalFrame frame) => (T)Moved(argument, frame.Into)!;

    /// <summary>
    /// The work done in the frame, and all that comes of it brought out: its records to the open <see cref="HistoryLog"/>, its
    /// warnings and what it stated to the step running, its shapes, or its failure.
    /// </summary>
    private static TMade Within<TMade>(LocalFrame frame, WarningsScope openWarnings, Func<TMade> work)
    {
        using var inUse = frame.Use();
        using var records = HistoryLog.OpenIn(frame);
        using var warnings = openWarnings(frame);
        try
        {
            return (TMade)MovedBack(work(), new(frame, Out: true));
        }
        catch (ModelingException e) when (e.HoldsShapes)
        {
            throw e.MovedBack(frame);
        }
    }

    // ---- what goes in ----

    /// <summary>Whether an argument of <paramref name="type"/> holds a place, so <see cref="Moved"/> moves it; false where it holds
    /// none and is passed on; null where it isn't known, which <see cref="Moved"/> throws at.</summary>
    internal static bool? HoldsAPlace(Type type)
    {
        type = Nullable.GetUnderlyingType(type) ?? type;
        if (type.IsArray)
            return HoldsAPlace(type.GetElementType()!) is true ? true : null;
        if (type.IsGenericType)
            return type.GetGenericArguments() is [var of] && HoldsAPlace(of) is true && type.GetGenericTypeDefinition() is var kind
                   && (kind == typeof(IReadOnlyList<>) || kind == typeof(List<>) || kind == typeof(ShapeList<>) || kind == typeof(ImmutableArray<>)) ? true : null;
        if (typeof(IShape).IsAssignableFrom(type) && type.IsValueType)
            return true;
        if (type == typeof(Point3D) || type == typeof(Frame3D) || type == typeof(Axis3D) || type == typeof(Placement)
            || type == typeof(PlaceOrShape) || type == typeof(Kerf.Fillets.EdgeFillet) || typeof(IHoldsPlaces).IsAssignableFrom(type))
            return true;
        // A vector is a direction or a distance along one. A point given as a vector would be wrong here: give the point
        if (type.IsPrimitive || type.IsEnum || type == typeof(string) || type == typeof(Angle) || type == typeof(Vector3D) || type == typeof(Direction3D)
            || typeof(IHoldsNoPlace).IsAssignableFrom(type) || type == typeof(Kerf.Booleans.BooleanOptions) || type == typeof(Kerf.Fillets.ChamferOptions))
            return false;
        return null;
    }

    /// <summary><paramref name="argument"/> moved by <paramref name="by"/> where it holds a place, as it is where it holds none.</summary>
    /// <exception cref="LayerFaultException">Its type isn't known here: whether it holds a place has to be said.</exception>
    internal static object? Moved(object? argument, Placement by)
    {
        switch (argument)
        {
            case null:
                return null;
            case Point3D point:
                return by.Transform * point;
            case Frame3D frame:
                return frame.Transformed(by.Transform);
            case Axis3D axis:
                return axis.Transformed(by.Transform);
            case Placement placement:
                return by * placement;
            case PlaceOrShape other:
                return new PlaceOrShape(Moved(other.Held, by)!);
            case IReadOnlyList<PlaceOrShape> others:
                return others.Select(o => (PlaceOrShape)Moved(o, by)!).ToList();
            case Kerf.Fillets.EdgeFillet fillet:
                // Its radius, or its law's, is by lengths along the chain, which don't move
                return fillet with { Edge = Relocation.Of(fillet.Edge, by) };
            case IReadOnlyList<Kerf.Fillets.EdgeFillet> fillets:
                return fillets.Select(f => (Kerf.Fillets.EdgeFillet)Moved(f, by)!).ToList();
            case IHoldsPlaces options:
                return options.Moved(by);
        }
        return OfKind<Shape>(argument, by) ?? OfKind<Face>(argument, by) ?? OfKind<Edge>(argument, by) ?? OfKind<Vertex>(argument, by)
            ?? OfKind<Solid>(argument, by) ?? OfKind<Wire>(argument, by) ?? OfKind<Shell>(argument, by) ?? OfKind<Compound>(argument, by)
            ?? (HoldsAPlace(argument.GetType()) is false ? argument
                : throw new LayerFaultException($"{argument.GetType().Name} is given to an operation that runs near the origin, and whether it holds a place isn't said (InFrame.HoldsAPlace)."));
    }

    // A shape of the kind, or a collection of them as the same type of collection (a List where only IReadOnlyList is asked)
    private static object? OfKind<T>(object argument, Placement by) where T : struct, IShape<T> => argument switch
    {
        T one => Relocation.Of(one, by),
        ShapeList<T> list => new ShapeList<T>(list.Select(s => Relocation.Of(s, by))),
        ImmutableArray<T> array => array.IsDefault ? array : ImmutableArray.CreateRange(array, s => Relocation.Of(s, by)),
        T[] array => Array.ConvertAll(array, s => Relocation.Of(s, by)),
        IReadOnlyList<T> list => list.Select(s => Relocation.Of(s, by)).ToList(),
        _ => null,
    };

    // The shapes an argument holds that say where the operation is. The vertices and faces its options name are its shapes' own
    private static void AddShapes(object? argument, List<Shape> shapes)
    {
        switch (argument)
        {
            case IShape shape:
                shapes.Add(shape.AsShape());
                break;
            case PlaceOrShape { Held: IShape held }:
                shapes.Add(held.AsShape());
                break;
            case IReadOnlyList<PlaceOrShape> list:
                foreach (var other in list)
                    AddShapes(other, shapes);
                break;
            default:
                _ = AddOfKind<Shape>(argument, shapes) || AddOfKind<Face>(argument, shapes) || AddOfKind<Edge>(argument, shapes) || AddOfKind<Vertex>(argument, shapes)
                    || AddOfKind<Solid>(argument, shapes) || AddOfKind<Wire>(argument, shapes) || AddOfKind<Shell>(argument, shapes) || AddOfKind<Compound>(argument, shapes);
                break;
        }
    }

    // A default array holds none, and would throw at being read
    private static bool AddOfKind<T>(object? argument, List<Shape> shapes) where T : struct, IShape<T>
    {
        if (argument is not IReadOnlyList<T> list)
            return false;
        if (argument is not ImmutableArray<T> { IsDefault: true })
            shapes.AddRange(list.Select(s => s.AsShape()));
        return true;
    }

    // ---- what comes out ----

    // A type the operations return: another is an oversight, as its shapes would be left near the origin
    private static object MovedBack(object? made, Passage outward) => made switch
    {
        Shape shape => Relocation.Of(shape, outward),
        ShapeList<Shape> list => new ShapeList<Shape>(list.Select(s => Relocation.Of(s, outward))),
        (ShapeList<Shape> list, double figure) => (new ShapeList<Shape>(list.Select(s => Relocation.Of(s, outward))), figure),
        (Shape shape, null) => (Relocation.Of(shape, outward), (ModelHistory?)null),
        (Shape shape, ModelHistory record) => (Relocation.Of(shape, outward), (ModelHistory?)record.Moved(outward)),
        ShapeExtensions.SortedSplit split => split.Moved(outward),
        Made operation => operation.Moved(outward),
        _ => throw new LayerFaultException($"{made?.GetType().Name ?? "Nothing"} is made by an operation that runs near the origin, and how to move it back isn't said (InFrame.MovedBack)."),
    };
}

/// <summary>Opens the scope that collects the warnings of work in a frame, or gives null where no step is running: <c>WarningLog.OpenIn</c>, which is in
/// an area above this one, so each operation gives it.</summary>
internal delegate IDisposable? WarningsScope(LocalFrame frame);

/// <summary>An operation's options that hold a place, a face or a vertex of the shapes given.</summary>
internal interface IHoldsPlaces
{
    /// <summary>These options with their places moved by <paramref name="by"/>.</summary>
    object Moved(Placement by);
}

/// <summary>An operation's options that hold no place: nothing in them says where anything is.</summary>
internal interface IHoldsNoPlace;

/// <summary>Marks an operation's work that <see cref="InFrame.Run{TA, TMade}(Func{TA, TMade}, WarningsScope, TA)"/> runs, for the test that lists them.</summary>
[AttributeUsage(AttributeTargets.Method)]
internal sealed class NearOriginAttribute : Attribute;

/// <summary>A shape, point, placement, plane or axis given to an operation that takes any of them (a <see cref="CurveExtent"/>'s, or a splitter).</summary>
internal readonly record struct PlaceOrShape(object Held);

/// <summary>
/// What an operation's work made, for the operation to make its object of where the part is: the pieces, the record and how the
/// object is credited (<see cref="ModelShape.MadeBy(ModelHistory?, CreditRule, string, IEnumerable{Shape}?, TagTrust, ModelHistory?, Transform3D?)"/>).
/// </summary>
/// <param name="Pieces">The shapes made.</param>
/// <param name="Wrap">The object of the pieces; it holds no shape of its own.</param>
/// <param name="Record">What became of each sub-shape.</param>
/// <param name="Rule">Whose the result's sub-shapes are.</param>
/// <param name="Name">The step's name.</param>
internal sealed record Made(IReadOnlyList<Shape> Pieces, Func<IReadOnlyList<Shape>, ModelShape> Wrap, ModelHistory? Record, CreditRule Rule, string Name)
{
    /// <summary>The sub-shapes given that are gone and whose images are the step's own.</summary>
    internal IReadOnlyList<Shape>? Gone { get; init; }

    internal TagTrust Trust { get; init; } = TagTrust.Sure;

    internal ModelHistory? Partial { get; init; }

    /// <summary>Whether it is exact by representation, and so as sure as its inputs are (<see cref="Assured.Inputs"/>).</summary>
    internal bool Exact { get; init; }

    /// <summary>Whether it is one prism of one face, along the face's normal, with nothing done to it since (kernel decision 88207).</summary>
    internal bool OnePrism { get; init; }

    /// <summary>For an extrusion: whether each solid is a straight prism of a flat face whose outline was checked, and its walls the outline's edges'.</summary>
    internal bool StraightPrisms { get; init; }

    internal ModelShape Object() => Wrap(Pieces).MadeBy(Record, Rule, Name, Gone, Trust, Partial);

    internal Made Moved(Passage by) => this with
    {
        Pieces = [.. Pieces.Select(p => Relocation.Of(p, by))],
        Record = Record?.Moved(by),
        Gone = Gone?.Select(g => Relocation.Of(g, by)).ToList(),
        Partial = Partial?.Moved(by),
    };
}
