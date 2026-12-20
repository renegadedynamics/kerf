
namespace Kerf.Modeling;

/// <summary>
/// A selection written as plain values: the faces, edges or vertices of a shape, narrowed by a few filters and
/// groups, such as <c>Faces().Where(GeometryKind.Plane).GroupBy(Axis3D.ZAxis).Last()</c>. It can be kept (in a cell, say) and
/// applied again to a changed model, where a picked face itself would be lost.
/// </summary>
/// <remarks>
/// <see cref="For(IShape, IEnumerable{Shape}, int, int)"/> finds selectors for faces, edges or vertices picked in a
/// viewer, one or several, cheapest first. Each is checked against the shape it was found for: applied to it, it gives
/// exactly the picked sub-shapes.
/// </remarks>
public sealed class Selector : IEquatable<Selector>
{
    /// <summary>A selector of <paramref name="of"/> (faces, edges or vertices) narrowed by <paramref name="steps"/>.</summary>
    /// <exception cref="ArgumentException"><paramref name="of"/> isn't Face, Edge or Vertex.</exception>
    public Selector(ShapeKind of, IEnumerable<Stage> steps)
    {
        if (of is not (ShapeKind.Face or ShapeKind.Edge or ShapeKind.Vertex))
            throw new LayerArgumentException($"A selector selects faces, edges or vertices, not {of}", nameof(of));
        ShapeKind = of;
        Steps = [.. steps];
    }

    /// <summary>What is selected: faces, edges or vertices.</summary>
    public ShapeKind ShapeKind { get; }

    /// <summary>The filters and groups, in order.</summary>
    public IReadOnlyList<Stage> Steps { get; }

    /// <summary>The sub-shapes of <paramref name="shape"/> this selects.</summary>
    /// <returns>
    /// The sub-shapes, or a failure where a step can't be applied to the shapes it was given
    /// (<see cref="ModelingDiagnostics.SelectorNotApplicable"/>): a group by radius over straight edges, say, as when the model
    /// a selector was kept for has changed. The error names the step, as its <see cref="DiagnosticValue.Step"/> value (from 0)
    /// and in words, and carries the shapes the step couldn't measure. A <see cref="Tagged"/> step that finds nothing fails
    /// with the tag's own code (<see cref="ModelingDiagnostics.TagNotFound"/>, <see cref="ModelingDiagnostics.TagNotCarried"/>),
    /// with the step's value too.
    /// </returns>
    /// <remarks>Give the object itself (<c>Apply(part)</c>), not its kernel shape (<c>Apply(part.Shape)</c>): tags are the
    /// object's, and a kernel shape carries none.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="shape"/> is null.</exception>
    public Result<ShapeList<Shape>> Apply(IShape shape)
    {
        LayerArgumentNullException.ThrowIfNull(shape);
        return Failures.Carrying(() => ApplyCore(shape));
    }

    private Result<ShapeList<Shape>> ApplyCore(IShape shape)
    {
        var selected = ShapeKind switch
        {
            ShapeKind.Face => shape.Faces().AsShapes(),
            ShapeKind.Edge => shape.Edges().AsShapes(),
            _ => shape.Vertices().AsShapes(),
        };
        for (int i = 0; i < Steps.Count; i++)
        {
            // A tag that finds nothing is the tag's failure, not a step that can't be applied (decision 3403)
            if (Steps[i] is Tagged tagged)
            {
                if (!ShapeSelection.TaggedIn(shape, tagged.Tag, ShapeKind, out var found, out var error))
                    return Result<ShapeList<Shape>>.Failure(error.WithValue(DiagnosticValue.Step, i));
                var set = new HashSet<Shape>(found, ShapeComparer.Same);
                selected = selected.Where(set.Contains);
                continue;
            }
            try
            {
                selected = Steps[i].Apply(selected);
            }
            // A measure a shape hasn't (modeling.not-measurable), or one the kernel couldn't confirm: the layer's own failures,
            // never a caller's misuse, which still throws
            catch (Exception e) when (Failures.IsFailure(e))
            {
                return Result<ShapeList<Shape>>.Failure(NotApplicable(i, selected, e).Diagnostics);
            }
        }
        return Result<ShapeList<Shape>>.Success(selected);
    }

    // A step that threw, said as the selector's failure: which step, and which of the shapes it was given it can't measure, each
    // tried alone (so only when it has failed)
    private ModelingException NotApplicable(int index, ShapeList<Shape> given, Exception failure)
    {
        var step = Steps[index];
        Shape[] unsuited = [.. given.Where(s =>
        {
            try
            {
                // The list's origin kept: a convexity step measures against it
                step.Apply(new ShapeList<Shape>([s], given.Origin));
                return false;
            }
            catch (Exception e) when (Failures.IsFailure(e))
            {
                return true;
            }
        })];
        return NotApplicable(ToString(), index, step, ShapeKind, given.Count, unsuited, failure);
    }

    /// <summary>
    /// The failure of step <paramref name="index"/> of <paramref name="selector"/>, given <paramref name="given"/> shapes of
    /// which <paramref name="unsuited"/> can't be measured alone. Where each can be alone but not all together, it says so and
    /// names none: which are at fault isn't known.
    /// </summary>
    internal static ModelingException NotApplicable(string selector, int index, Stage step, ShapeKind of, int given, Shape[] unsuited, Exception failure)
    {
        var kind = of switch { ShapeKind.Face => "face", ShapeKind.Edge => "edge", _ => "vertex" };
        var kinds = kind == "vertex" ? "vertices" : kind + "s";
        var them = given == 1 ? $"the {kind} it was given"
            : unsuited.Length == given ? $"all of the {given} {kinds} it was given"
            : unsuited.Length > 0 ? $"{unsuited.Length.ToString(System.Globalization.CultureInfo.InvariantCulture)} of the {given} {kinds} it was given"
            : $"the {given} {kinds} it was given together, though it can be to each alone";
        var error = Diagnostic.Error(ModelingDiagnostics.SelectorNotApplicable,
                                     $"Step {index + 1} of {selector}, {step}, can't be applied to {them}: {failure.Message}")
                              .WithShapes(unsuited)
                              .WithValue(DiagnosticValue.Step, index);
        return Failures.Failed([error], failure);
    }

    /// <summary>The selector as C#: <c>Faces().GroupBy(Axis3D.ZAxis).Last()</c>.</summary>
    public override string ToString() =>
        (ShapeKind switch { ShapeKind.Face => "Faces()", ShapeKind.Edge => "Edges()", _ => "Vertices()" }) + string.Concat(Steps.Select(s => "." + s));

    /// <inheritdoc/>
    public bool Equals(Selector? other) => other is not null && ShapeKind == other.ShapeKind && Steps.SequenceEqual(other.Steps);

    /// <inheritdoc/>
    public override bool Equals(object? obj) => obj is Selector s && Equals(s);

    /// <inheritdoc/>
    public override int GetHashCode() => Steps.Aggregate(ShapeKind.GetHashCode(), HashCode.Combine);

    // ---- Steps ----

    // The defaults of ShapeSelection's own arguments, which a step's are too
    private static readonly Angle AngleTolerance = Angle.FromDegrees(1e-5);
    private const int DefaultDigits = 6;

    /// <summary>
    /// One filter, sort or group of a <see cref="Selector"/>: one for each of <see cref="ShapeSelection"/>'s selections that takes
    /// plain values (API review row 28), so any such selection can be kept as a value. The set is closed: each step's
    /// <c>ToString</c> is the C# of its call, and steps are equal when their values are.
    /// </summary>
    /// <remarks>
    /// The text and the step select the same, but for one difference: a group step whose index is past the groups there are
    /// (<c>GroupBy(Axis3D.YAxis)[40]</c>, or <c>First()</c> of no groups) selects nothing, where its text, run as C#, throws as an
    /// index past a list's end does. A step is kept for a model that may change, and one group fewer is the model's, not
    /// a mistake in the call; the text is the call as a caller would write it, for a model they can see.
    /// </remarks>
    public abstract record Stage
    {
        private protected Stage() { }

        internal abstract ShapeList<Shape> Apply(ShapeList<Shape> shapes);

        // The step's values as C#, so that ToString is C# a caller can paste after Faces() whatever the values are
        // A preset is named where the value is the preset, exactly (==), so the text and the step select the same: an axis
        // tilted by 4e-6 radians is written as itself, not as Axis3D.ZAxis (review 1, S4). Any other axis or frame is written
        // so that it reads back to exactly the same numbers (decision 3061): Axis3D.Through and Frame3D.At normalize what
        // they're given, so the vector written is the one, of the direction and its neighbors a few units in the last place
        // away, that they turn into the direction itself
        private protected static string Name(Axis3D axis) =>
            axis == Axis3D.XAxis ? "Axis3D.XAxis" : axis == Axis3D.YAxis ? "Axis3D.YAxis" : axis == Axis3D.ZAxis ? "Axis3D.ZAxis"
            : $"Axis3D.Through({Name(axis.Origin)}, {Name(Exact(axis.Direction, v => Axis3D.Through(axis.Origin, v).Direction))})";

        private static readonly (Frame3D Frame, string Name)[] Frames =
        [
            (Frame3D.XY, "Frame3D.XY"), (Frame3D.YZ, "Frame3D.YZ"), (Frame3D.ZX, "Frame3D.ZX"), (Frame3D.XZ, "Frame3D.XZ"),
            (Frame3D.YX, "Frame3D.YX"), (Frame3D.ZY, "Frame3D.ZY"), (Frame3D.Back, "Frame3D.Back"), (Frame3D.Left, "Frame3D.Left"),
            (Frame3D.Bottom, "Frame3D.Bottom"), (Frame3D.Isometric, "Frame3D.Isometric"),
        ];

        private protected static string Name(Frame3D frame)
        {
            foreach (var (preset, name) in Frames)
            {
                if (frame == preset)
                    return name;
            }

            // A plane step holds its frame at its origin with its normal (Normal): that, written, reads back exactly
            Vector3D z = Exact(frame.ZDirection, v => Frame3D.At(frame.Origin, null, v).ZDirection);
            if (Bits(Frame3D.At(frame.Origin, null, z)) != Bits(frame))
                throw new InvalidOperationException($"The selector can't write {frame} as C# that reads back to it exactly: give the step a frame at its origin with its normal (Frame3D.At(origin, zDirection: normal)).");
            return $"Frame3D.At({Name(frame.Origin)}, zDirection: {Name(z)})";
        }

        // A frame as a plane step holds it: at its origin with its normal, the kernel's X direction for that normal; a preset
        // as it is
        private protected static Frame3D Normal(Frame3D frame)
        {
            if (Frames.Any(p => frame == p.Frame))
                return frame;
            return Frame3D.At(frame.Origin, null, Exact(frame.ZDirection, v => Frame3D.At(frame.Origin, null, v).ZDirection));
        }

        private static (long, long, long, long, long, long, long, long, long) Bits(Frame3D f)
            => (BitConverter.DoubleToInt64Bits(f.XDirection.X), BitConverter.DoubleToInt64Bits(f.XDirection.Y), BitConverter.DoubleToInt64Bits(f.XDirection.Z),
                BitConverter.DoubleToInt64Bits(f.YDirection.X), BitConverter.DoubleToInt64Bits(f.YDirection.Y), BitConverter.DoubleToInt64Bits(f.YDirection.Z),
                BitConverter.DoubleToInt64Bits(f.ZDirection.X), BitConverter.DoubleToInt64Bits(f.ZDirection.Y), BitConverter.DoubleToInt64Bits(f.ZDirection.Z));

        // The vector that make turns into the direction exactly: the direction itself, or failing that the nearest of it,
        // scaled, and its neighbors up to three units in the last place away in each component
        private static Vector3D Exact(Direction3D direction, Func<Vector3D, Direction3D> make)
        {
            // 1, then 1.25 to 20 by quarters: a normalized vector loses its scale, but not how it was rounded
            foreach (double scale in Enumerable.Range(0, 77).Select(k => k == 0 ? 1.0 : 1 + k * 0.25))
            {
                Vector3D start = direction.ToVector() * scale;
                double[] xs = Near(start.X), ys = Near(start.Y), zs = Near(start.Z);
                foreach (double x in xs)
                    foreach (double y in ys)
                        foreach (double z in zs)
                        {
                            var v = new Vector3D(x, y, z);
                            Direction3D made;
                            try
                            {
                                made = make(v);
                            }
                            catch (ArgumentException)
                            {
                                continue;
                            }
                            if (Same(made.X, direction.X) && Same(made.Y, direction.Y) && Same(made.Z, direction.Z))
                                return v;
                        }
            }
            throw new InvalidOperationException($"The selector can't write {direction} as C# that reads back to it exactly.");

            // The number, then its neighbors outwards
            static double[] Near(double d)
            {
                double[] near = new double[7];
                near[0] = d;
                double down = d, up = d;
                for (int i = 1; i <= 3; i++)
                {
                    down = Math.BitDecrement(down);
                    up = Math.BitIncrement(up);
                    near[2 * i - 1] = down;
                    near[2 * i] = up;
                }
                return near;
            }

            static bool Same(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
        }

        private protected static string Name(Point3D point) => $"new Point3D({Name(point.X)}, {Name(point.Y)}, {Name(point.Z)})";

        private protected static string Name(Vector3D vector) => $"new Vector3D({Name(vector.X)}, {Name(vector.Y)}, {Name(vector.Z)})";

        private protected static string Name(double value) =>
            double.IsNaN(value) ? "double.NaN"
            : double.IsPositiveInfinity(value) ? "double.PositiveInfinity"
            : double.IsNegativeInfinity(value) ? "double.NegativeInfinity"
            // A direction's -0 is 0 in C#'s eyes and the reader's
            : value == 0 ? "0"
            : value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);

        // ", tolerance: 0.001" where the step's own isn't the selection's default, so the text is the call as it would be written
        private protected static string Named(string name, double value, double byDefault) =>
            value.Equals(byDefault) ? "" : $", {name}: {Name(value)}";

        // A tolerance given, or nothing for the default the rule in force applies (decision 97807)
        private protected static string Named(string name, double? value) =>
            value is { } given ? $", {name}: {Name(given)}" : "";

        private protected static string Named(string name, int value, int byDefault) =>
            value == byDefault ? "" : $", {name}: {value.ToString(System.Globalization.CultureInfo.InvariantCulture)}";

        // An angle as C#: in the unit it was made in, so that the text reads back as the same angle
        private protected static string Named(string name, Angle value, Angle byDefault) =>
            value == byDefault ? "" : $", {name}: {AngleText(value)}";

        private static string AngleText(Angle angle)
        {
            string text = angle.ToString();
            return text.EndsWith('°') ? $"Angle.FromDegrees({text[..^1]})"
                : text.EndsWith(" rad", StringComparison.Ordinal) ? $"Angle.FromRadians({text[..^" rad".Length]})"
                : "Angle.Zero";   // the unitless zero prints its number alone
        }

        private protected static string Named(string name, bool value, bool byDefault) =>
            value == byDefault ? "" : $", {name}: {(value ? "true" : "false")}";
    }

    // ---- Filters ----

    /// <summary>The shapes of a geometry type: <c>Where(GeometryKind.Plane)</c>.</summary>
    public sealed record OfGeometryKind(GeometryKind GeometryKind) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.Where(GeometryKind);

        /// <inheritdoc/>
        public override string ToString() => $"Where(GeometryKind.{GeometryKind})";
    }

    /// <summary>The shapes not of a geometry type: <c>WhereNot(GeometryKind.Plane)</c>.</summary>
    public sealed record NotOfGeometryKind(GeometryKind GeometryKind) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.WhereNot(GeometryKind);

        /// <inheritdoc/>
        public override string ToString() => $"WhereNot(GeometryKind.{GeometryKind})";
    }

    /// <summary>
    /// The shapes of a convexity relative to the shape they were selected from: <c>Where(Convexity.Concave)</c>, the inner
    /// corners of a pocket.
    /// </summary>
    public sealed record OfConvexity(Convexity Convexity) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.Where(Convexity);

        /// <inheritdoc/>
        public override string ToString() => $"Where(Convexity.{Convexity})";
    }

    /// <summary>The shapes not of a convexity relative to the shape they were selected from: <c>WhereNot(Convexity.Smooth)</c>.</summary>
    public sealed record NotOfConvexity(Convexity Convexity) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.WhereNot(Convexity);

        /// <inheritdoc/>
        public override string ToString() => $"WhereNot(Convexity.{Convexity})";
    }

    /// <summary>
    /// The planar faces or linear edges parallel to an axis within <paramref name="Tolerance"/>: <c>ParallelTo(Axis3D.ZAxis)</c>.
    /// </summary>
    public sealed record ParallelTo(Axis3D Axis, Angle Tolerance) : Stage
    {
        /// <summary>Within the default tolerance, 1e-5°.</summary>
        public ParallelTo(Axis3D axis) : this(axis, AngleTolerance)
        {
        }

        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.ParallelTo(Axis, Tolerance);

        /// <inheritdoc/>
        public override string ToString() => $"ParallelTo({Name(Axis)}{Named("tolerance", Tolerance, AngleTolerance)})";
    }

    /// <summary>The shapes <see cref="ParallelTo"/> leaves out: <c>NotParallelTo(Axis3D.ZAxis)</c>.</summary>
    public sealed record NotParallelTo(Axis3D Axis, Angle Tolerance) : Stage
    {
        /// <summary>Within the default tolerance, 1e-5°.</summary>
        public NotParallelTo(Axis3D axis) : this(axis, AngleTolerance)
        {
        }

        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.NotParallelTo(Axis, Tolerance);

        /// <inheritdoc/>
        public override string ToString() => $"NotParallelTo({Name(Axis)}{Named("tolerance", Tolerance, AngleTolerance)})";
    }

    /// <summary>
    /// The faces, wires and edges parallel to a plane within <paramref name="Tolerance"/>, an angle, an edge lying in a
    /// plane to within <paramref name="PlanarTolerance"/>, a distance (decision 3100): <c>ParallelTo(Frame3D.XY)</c>. Text
    /// written before 0.11, with no <c>planarTolerance</c>, reads as the default; its tolerance, a number of degrees, is
    /// the same angle, but an edge is now judged by it (see <c>ShapeSelection.ParallelTo(Frame3D, Angle?, double)</c>).
    /// </summary>
    public sealed record ParallelToPlane(Frame3D Frame, Angle Tolerance, double? PlanarTolerance = null) : Stage
    {
        /// <summary>The plane: the frame given, at its origin with its normal, its X direction the kernel's for that normal
        /// (<c>Frame3D.At(origin, zDirection: normal)</c>), so that its text reads back to it exactly; a preset is kept as
        /// it is (decision 3061). Only the normal counts in the selection.</summary>
        public Frame3D Frame { get; } = Normal(Frame);

        /// <summary>Within the default tolerances, 1e-5° and the query rule's distance (<see cref="ModelingTolerances.Query"/>).</summary>
        public ParallelToPlane(Frame3D frame) : this(frame, AngleTolerance)
        {
        }

        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.ParallelTo(Frame, Tolerance, PlanarTolerance);

        /// <inheritdoc/>
        public override string ToString() =>
            $"ParallelTo({Name(Frame)}{Named("tolerance", Tolerance, AngleTolerance)}{Named("planarTolerance", PlanarTolerance)})";
    }

    /// <summary>The shapes <see cref="ParallelToPlane"/> leaves out: <c>NotParallelTo(Frame3D.XY)</c>.</summary>
    public sealed record NotParallelToPlane(Frame3D Frame, Angle Tolerance, double? PlanarTolerance = null) : Stage
    {
        /// <summary>The plane: the frame given, at its origin with its normal, its X direction the kernel's for that normal
        /// (<c>Frame3D.At(origin, zDirection: normal)</c>), so that its text reads back to it exactly; a preset is kept as
        /// it is (decision 3061). Only the normal counts in the selection.</summary>
        public Frame3D Frame { get; } = Normal(Frame);

        /// <summary>Within the default tolerances, 1e-5° and the query rule's distance (<see cref="ModelingTolerances.Query"/>).</summary>
        public NotParallelToPlane(Frame3D frame) : this(frame, AngleTolerance)
        {
        }

        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.NotParallelTo(Frame, Tolerance, PlanarTolerance);

        /// <inheritdoc/>
        public override string ToString() =>
            $"NotParallelTo({Name(Frame)}{Named("tolerance", Tolerance, AngleTolerance)}{Named("planarTolerance", PlanarTolerance)})";
    }

    /// <summary>
    /// The shapes whose center lies between two positions along an axis, sorted along it: <c>Between(Axis3D.ZAxis, 0, 5)</c>.
    /// </summary>
    public sealed record Between(Axis3D Axis, double Minimum, double Maximum, bool IncludeMinimum = true, bool IncludeMaximum = true) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.Between(Axis, Minimum, Maximum, IncludeMinimum, IncludeMaximum);

        /// <inheritdoc/>
        public override string ToString() =>
            $"Between({Name(Axis)}, {Name(Minimum)}, {Name(Maximum)}{Named("includeMinimum", IncludeMinimum, true)}{Named("includeMaximum", IncludeMaximum, true)})";
    }

    /// <summary>
    /// The shapes whose measure is within <paramref name="Tolerance"/> of a value: <c>WithValue(ShapeKey.Radius, 2)</c>. A
    /// shape without the measure (the radius of a planar face) doesn't match.
    /// </summary>
    public sealed record WithValue(ShapeKey Key, double Value, double? Tolerance = null) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.WithValue(Key, Value, Tolerance);

        /// <inheritdoc/>
        public override string ToString() => $"WithValue(ShapeKey.{Key}, {Name(Value)}{Named("tolerance", Tolerance)})";
    }

    /// <summary>The shapes <see cref="WithValue"/> leaves out, those without the measure among them: <c>WithoutValue(ShapeKey.Radius, 2)</c>.</summary>
    public sealed record WithoutValue(ShapeKey Key, double Value, double? Tolerance = null) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.WithoutValue(Key, Value, Tolerance);

        /// <inheritdoc/>
        public override string ToString() => $"WithoutValue(ShapeKey.{Key}, {Name(Value)}{Named("tolerance", Tolerance)})";
    }

    // ---- Tags ----

    /// <summary>
    /// The shapes carrying a tag on the object selected from: <c>Tagged("A")</c> (decision 3403). A filter, keeping the order
    /// it is given; two in a selector keep what carries both tags. Whether the tag finds anything is asked of the whole
    /// object, of the selector's kind: none of its faces carrying it fails (<see cref="ModelingDiagnostics.TagNotFound"/>, or
    /// <see cref="ModelingDiagnostics.TagNotCarried"/> where the tag is on an object this one was made from), while earlier
    /// steps that narrowed the shapes to none of them simply leave none.
    /// </summary>
    public sealed record Tagged : Stage
    {
        /// <summary>The step for <paramref name="tag"/>.</summary>
        /// <exception cref="ArgumentException"><paramref name="tag"/> isn't a tag's text (1 to 32 letters, digits, '-' and
        /// '_', starting with a letter).</exception>
        public Tagged(string tag) => Tag = TagTable.Checked(tag, nameof(tag));

        /// <summary>The tag.</summary>
        public string Tag { get; }

        // Applied by Selector.Apply, which has the object; on a list alone, through the list's origin
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => shapes.Tagged(Tag);

        /// <inheritdoc/>
        public override string ToString() => $"Tagged(\"{Tag}\")";
    }

    // ---- Sorts ----

    /// <summary>
    /// The shapes sorted by the position of their centres along an axis, or the furthest first if
    /// <paramref name="Descending"/>: <c>OrderBy(Axis3D.XAxis)</c>, <c>OrderByDescending(Axis3D.XAxis)</c>.
    /// </summary>
    public sealed record OrderByAxis(Axis3D Axis, bool Descending = false) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => Descending ? shapes.OrderByDescending(Axis) : shapes.OrderBy(Axis);

        /// <inheritdoc/>
        public override string ToString() => $"{(Descending ? "OrderByDescending" : "OrderBy")}({Name(Axis)})";
    }

    /// <summary>
    /// The shapes sorted by a measure, the smallest first, or the largest if <paramref name="Descending"/>:
    /// <c>OrderBy(ShapeKey.Length)</c>. A sort by radius leaves out the shapes without one.
    /// </summary>
    public sealed record OrderByKey(ShapeKey Key, bool Descending = false) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => Descending ? shapes.OrderByDescending(Key) : shapes.OrderBy(Key);

        /// <inheritdoc/>
        public override string ToString() => $"{(Descending ? "OrderByDescending" : "OrderBy")}(ShapeKey.{Key})";
    }

    /// <summary>
    /// The shapes sorted by their distance to a point, the nearest first, or the furthest if <paramref name="Descending"/>:
    /// <c>OrderByDistanceTo(new Point3D(0, 0, 10))</c>.
    /// </summary>
    public sealed record OrderByDistanceTo(Point3D Point, bool Descending = false) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) =>
            Descending ? shapes.OrderByDescendingDistanceTo(Point) : shapes.OrderByDistanceTo(Point);

        /// <inheritdoc/>
        public override string ToString() => $"{(Descending ? "OrderByDescendingDistanceTo" : "OrderByDistanceTo")}({Name(Point)})";
    }

    // ---- Groups ----

    /// <summary>
    /// A group along an axis, by its index from the start (0 is the first) or, if negative, from the end (-1 is the
    /// last), the positions rounded to <paramref name="Digits"/> decimal places: <c>GroupBy(Axis3D.ZAxis).Last()</c>,
    /// <c>GroupBy(Axis3D.XAxis)[2]</c>. An index past the groups selects nothing.
    /// </summary>
    public sealed record GroupByAxis(Axis3D Axis, int Index, int Digits = DefaultDigits) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => Pick(shapes.GroupBy(Axis, Digits), Index);

        /// <inheritdoc/>
        public override string ToString() => $"GroupBy({Name(Axis)}{Named("digits", Digits, DefaultDigits)}){Indexed(Index)}";
    }

    /// <summary>
    /// A group by a measure, indexed as <see cref="GroupByAxis"/> is: <c>GroupBy(ShapeKey.Area).Last()</c> is the
    /// group of the largest.
    /// </summary>
    public sealed record GroupByKey(ShapeKey Key, int Index, int Digits = DefaultDigits) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => Pick(shapes.GroupBy(Key, Digits), Index);

        /// <inheritdoc/>
        public override string ToString() => $"GroupBy(ShapeKey.{Key}{Named("digits", Digits, DefaultDigits)}){Indexed(Index)}";
    }

    /// <summary>
    /// A group by convexity relative to the shape the shapes were selected from, the groups in the enum's order and indexed
    /// as <see cref="GroupByAxis"/> is: <c>GroupByConvexity().First()</c>.
    /// </summary>
    public sealed record GroupByConvexity(int Index) : Stage
    {
        internal override ShapeList<Shape> Apply(ShapeList<Shape> shapes) => Pick(shapes.GroupByConvexity(), Index);

        /// <inheritdoc/>
        public override string ToString() => $"GroupByConvexity(){Indexed(Index)}";
    }

    private static ShapeList<Shape> Pick<TKey>(ShapeGroups<Shape, TKey> groups, int index)
    {
        var at = index < 0 ? groups.Count + index : index;
        return at >= 0 && at < groups.Count ? groups[at] : [];
    }

    private static string Indexed(int index) => index switch
    {
        0 => ".First()",
        -1 => ".Last()",
        < 0 => $"[^{-index}]",
        _ => $"[{index}]",
    };

    // ---- Finding selectors ----

    /// <summary>
    /// Selectors that pick exactly <paramref name="picked"/>, a face, edge or vertex of <paramref name="shape"/>: up to
    /// <paramref name="count"/>, cheapest first, as <see cref="For(IShape, IEnumerable{Shape}, int, int)"/> ranks them
    /// for a set of one. Empty if nothing of up to <paramref name="maxSteps"/> steps picks it alone.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="picked"/> isn't a face, edge or vertex of the shape.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="count"/> is less than 1, or <paramref name="maxSteps"/> is negative.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="shape"/> is null.</exception>
    public static IReadOnlyList<Selector> For(IShape shape, Shape picked, int count = 3, int maxSteps = 3) =>
        Find(shape, [picked], count, maxSteps);

    /// <summary>
    /// Selectors that pick exactly the set <paramref name="picked"/>, faces, edges or vertices of
    /// <paramref name="shape"/> (all of one kind), such as a box's four top edges giving
    /// <c>Edges().GroupBy(Axis3D.ZAxis).Last()</c>: up to <paramref name="count"/>, cheapest first. Empty if nothing of up to
    /// <paramref name="maxSteps"/> steps picks the set alone. A pick given twice counts once.
    /// </summary>
    /// <remarks>
    /// <para>A selector's cost is the sum of its steps' costs, each step 4 plus its move's:</para>
    /// <list type="bullet">
    /// <item>a group at either end of the model's X, Y or Z axis, 0;</item>
    /// <item>a filter by geometry type or by being parallel to an axis, 1;</item>
    /// <item>the smallest or largest area, length, radius or volume, 2;</item>
    /// <item>a group further in along an axis, 5 plus its place from the nearer end (6 for the second group);</item>
    /// <item>the nearest or furthest from the origin (<see cref="ShapeKey.Distance"/>), 12.</item>
    /// </list>
    /// <para>Where <paramref name="shape"/> is an object and one of its tags is on exactly the picks, <c>Tagged</c> of it
    /// comes first, at no cost: a tag is what the model's maker named, and stays as the model changes (decision 3403).</para>
    /// <para>So two end groups (8) come before one inner group (10 at least), and a selector of end groups and filters
    /// within three steps before one by distance (16), which moving the part changes. A selector holding a simpler one
    /// already given (a filter that changes nothing for the pick's sake) is left out. Each selector is applied to the
    /// shape before it is returned, and gives exactly the picks.</para>
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="picked"/> is null.</exception>
    /// <exception cref="ArgumentException"><paramref name="picked"/> is empty, mixes faces, edges and vertices, or holds
    /// something that isn't a face, edge or vertex of the shape.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="count"/> is less than 1, or <paramref name="maxSteps"/> is negative.</exception>
    public static IReadOnlyList<Selector> For(IShape shape, IEnumerable<Shape> picked, int count = 3, int maxSteps = 3)
    {
        LayerArgumentNullException.ThrowIfNull(picked);
        return Find(shape, [.. picked], count, maxSteps);
    }

    private static List<Selector> Find(IShape shape, List<Shape> picked, int count, int maxSteps)
    {
        LayerArgumentNullException.ThrowIfNull(shape);
        if (picked.Count == 0)
            throw new LayerArgumentException("Nothing was picked", nameof(picked));
        foreach (var pick in picked)
            if (pick.IsDefault || pick.Type is not (ShapeKind.Face or ShapeKind.Edge or ShapeKind.Vertex))
                throw new LayerArgumentException($"Only a face, edge or vertex can be picked, not a {TopoUtil.KindName(pick)}", nameof(picked));
        var of = picked[0].Type;
        int mixed = picked.FindIndex(p => p.Type != of);
        if (mixed >= 0)
            throw new LayerArgumentException(
                $"The picks must be all faces, all edges or all vertices, not both a {of.ToString().ToLowerInvariant()} and a {picked[mixed].Type.ToString().ToLowerInvariant()}",
                nameof(picked));
        LayerArgumentOutOfRangeException.ThrowIfLessThan(count, 1);
        LayerArgumentOutOfRangeException.ThrowIfNegative(maxSteps);

        var all = new Selector(of, []).Apply(shape).Value;
        var index = new Dictionary<Shape, int>(all.Count, ShapeComparer.Same);
        for (int i = 0; i < all.Count; i++)
            index.TryAdd(all[i], i);
        var wanted = picked.ToHashSet(ShapeComparer.Same);
        var targets = new int[wanted.Count];
        int t = 0;
        foreach (var pick in wanted)
            targets[t++] = index.TryGetValue(pick, out int at)
                ? at
                : throw new LayerArgumentException($"The {of.ToString().ToLowerInvariant()} isn't one of the shape's", nameof(picked));
        Array.Sort(targets);

        var found = new List<Selector>();
        // A tag on exactly the picks first (decision 3403); never one the object would refuse
        if (shape is ModelShape model && model.TagsHere is { } tags)
            foreach (var tag in tags.Placed.Keys)
                if (found.Count < count && model.TryTagged(tag, of, out var tagged, out _)
                    && tagged.Count == wanted.Count && wanted.SetEquals(tagged))
                    found.Add(new Selector(of, [new Tagged(tag)]));
        if (found.Count == count)
            return found;
        foreach (var steps in new Search(all, targets).Run(maxSteps))
        {
            var selector = new Selector(of, steps);
            // The search models the selectors; applying one is the proof
            // A selector the search found may still not apply (a measure the search's model has that a step's can't take)
            if (!selector.Apply(shape).TryGetValue(out var result))
                continue;
            if (result.Count == wanted.Count && wanted.SetEquals(result))
                found.Add(selector);
            if (found.Count == count)
                break;
        }
        return found;
    }

    /// <summary>
    /// A cheapest-first search over sets of the candidates holding every target, to a number of steps. Each step's effect
    /// is worked out from keys measured once, rather than by running the selectors themselves.
    /// </summary>
    private sealed class Search
    {
        private static readonly Axis3D[] Axes = [Axis3D.ZAxis, Axis3D.XAxis, Axis3D.YAxis];
        private static readonly ShapeKey[] MeasureOrder = [ShapeKey.Area, ShapeKey.Length, ShapeKey.Radius, ShapeKey.Volume, ShapeKey.Distance];
        // The costs For's remarks give: a step, then each move on top of it
        private const int StepCost = 4, EndGroupCost = 0, FilterCost = 1, MeasureCost = 2, InnerGroupCost = 5, DistanceCost = 12;

        private readonly int _n;
        private readonly int _targets;
        // Each move narrows a set to the part holding the targets, at a cost, or doesn't apply
        private readonly List<Func<int[], (Stage Step, int Cost, int[] Set)?>> _moves = [];

        internal Search(ShapeList<Shape> all, int[] targets)
        {
            _n = all.Count;
            _targets = targets.Length;
            // Groups along the model's axes: the most robust as a model changes, the outermost most of all
            foreach (Axis3D axis in Axes)
            {
                var axisAsLocation = Placement.FromFrame(Frame3D.At(axis.Origin, zDirection: axis.Direction)).Inverted();
                var key = all.Select(o => (double?)Math.Round((axisAsLocation * Placement.At(o.Center())).Origin.Z, 6)).ToArray();
                if (Shared(key, targets) is { } want)
                    _moves.Add(set => Group(set, key, want, index => new GroupByAxis(axis, index), EndGroupCost, inner: true));
            }
            // Filters by type and direction, which every target passes
            var types = all.Select(o => Try(() => o.GeometryKind)).ToArray();
            if (types[targets[0]] is { } type && targets.All(i => types[i] == type))
                _moves.Add(set => Filter(set, i => types[i] == type, new OfGeometryKind(type)));
            foreach (Axis3D axis in Axes)
            {
                var parallel = all.ParallelTo(axis).ToHashSet(ShapeComparer.Same);
                if (targets.All(i => parallel.Contains(all[i])))
                {
                    var flags = all.Select(o => parallel.Contains(o)).ToArray();
                    _moves.Add(set => Filter(set, i => flags[i], new ParallelTo(axis)));
                }
            }
            // The smallest or largest of a measure, where every candidate has it
            foreach (var measure in MeasureOrder)
            {
                var key = all.Select(o => Try(() => Math.Round(Measures.Of(o, measure), 6))).ToArray();
                if (Shared(key, targets) is not { } want)
                    continue;
                int cost = measure == ShapeKey.Distance ? DistanceCost : MeasureCost;
                _moves.Add(set => Group(set, key, want, index => new GroupByKey(measure, index), cost, inner: false));
            }
        }

        /// <summary>
        /// The step lists that leave exactly the targets, cheapest first (a tie in the order the moves are tried), leaving
        /// out any that holds a simpler one already given.
        /// </summary>
        internal IEnumerable<IReadOnlyList<Stage>> Run(int maxSteps)
        {
            var start = Enumerable.Range(0, _n).ToArray();
            if (start.Length == _targets)
            {
                yield return [];
                yield break;
            }
            // Each set is widened once from its cheapest path, and again only from a path of fewer steps, which may
            // reach what the cheaper one can't within maxSteps
            var widened = new Dictionary<int[], int>(SetComparer.Instance);
            var queue = new PriorityQueue<(int[] Set, Path? Path), (int Cost, int Order)>();
            int order = 0;
            queue.Enqueue((start, null), (0, order++));
            var given = new List<Stage[]>();
            while (queue.TryDequeue(out var node, out var priority))
            {
                if (node.Set.Length == _targets)
                {
                    // Every set holds the targets, so one of their size is them
                    var steps = node.Path!.Steps();
                    if (!given.Any(simpler => IsSubsequence(simpler, steps)))
                    {
                        given.Add(steps);
                        yield return steps;
                    }
                    continue;
                }
                int depth = node.Path?.Depth ?? 0;
                if (depth == maxSteps || (widened.TryGetValue(node.Set, out int was) && was <= depth))
                    continue;
                widened[node.Set] = depth;
                foreach (var move in _moves)
                {
                    if (move(node.Set) is not { } narrowed || narrowed.Set.Length == node.Set.Length)
                        continue;
                    if (narrowed.Set.Length != _targets && widened.TryGetValue(narrowed.Set, out int at) && at <= depth + 1)
                        continue;
                    queue.Enqueue((narrowed.Set, new Path(narrowed.Step, node.Path)), (priority.Cost + StepCost + narrowed.Cost, order++));
                }
            }
        }

        private static (Stage, int, int[])? Filter(int[] set, Func<int, bool> keep, Stage step) =>
            (step, FilterCost, [.. set.Where(keep)]);

        /// <summary>
        /// The targets' group <paramref name="want"/>, by its index from the nearer end: an end group at
        /// <paramref name="endCost"/>, an inner one (if <paramref name="inner"/>) dearer the further in. Not applicable if
        /// any candidate lacks a key, as grouping it would throw.
        /// </summary>
        private static (Stage, int, int[])? Group(int[] set, double?[] key, double want, Func<int, Stage> step, int endCost, bool inner)
        {
            if (set.Any(i => key[i] is null))
                return null;
            var keys = set.Select(i => key[i]!.Value).Distinct().Order().ToList();
            int at = keys.BinarySearch(want), fromEnd = keys.Count - 1 - at;
            bool end = at == 0 || fromEnd == 0;
            if (!end && !inner)
                return null;
            int index = at <= fromEnd ? at : -(fromEnd + 1);
            int cost = end ? endCost : InnerGroupCost + Math.Min(at, fromEnd);
            return (step(index), cost, [.. set.Where(i => key[i] == want)]);
        }

        /// <summary>The key every target shares, or null if they differ or one lacks it (a move by it can't apply).</summary>
        private static double? Shared(double?[] key, int[] targets) =>
            key[targets[0]] is { } want && targets.All(i => key[i] == want) ? want : null;

        private static bool IsSubsequence(Stage[] small, Stage[] large)
        {
            int k = 0;
            foreach (var step in large)
                if (k < small.Length && small[k].Equals(step))
                    k++;
            return k == small.Length;
        }

        /// <summary>A path of steps, shared by the paths that go on from it.</summary>
        private sealed class Path(Stage step, Path? previous)
        {
            private readonly Stage _step = step;
            private readonly Path? _previous = previous;

            internal int Depth { get; } = (previous?.Depth ?? 0) + 1;

            internal Stage[] Steps()
            {
                var steps = new Stage[Depth];
                for (var p = this; p is not null; p = p._previous)
                    steps[p.Depth - 1] = p._step;
                return steps;
            }
        }

        /// <summary>Sets of candidates, in ascending order, compared by their members.</summary>
        private sealed class SetComparer : IEqualityComparer<int[]>
        {
            internal static SetComparer Instance { get; } = new();

            public bool Equals(int[]? x, int[]? y) => x.AsSpan().SequenceEqual(y);

            public int GetHashCode(int[] set)
            {
                var hash = new HashCode();
                foreach (int i in set)
                    hash.Add(i);
                return hash.ToHashCode();
            }
        }

        private static TValue? Try<TValue>(Func<TValue> get) where TValue : struct
        {
            try
            {
                return get();
            }
            // A measure a candidate hasn't (modeling.not-measurable) or the kernel couldn't confirm: no move by it
            catch (Exception e) when (Failures.IsFailure(e))
            {
                return null;
            }
        }
    }
}
