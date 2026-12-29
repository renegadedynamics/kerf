namespace Kerf.Modeling;

/// <summary>
/// The base of the sketch objects (<see cref="Rectangle"/>, <see cref="Circle"/>, …): a sketch of faces, aligned in X
/// and Y by their bounding box and then rotated about Z.
/// </summary>
public abstract class BaseSketchObject : Sketch
{
    /// <summary>A sketch object from a face or compound of faces.</summary>
    /// <param name="shape">The faces.</param>
    /// <param name="rotation">An angle to rotate them about Z.</param>
    /// <param name="align">How to align their bounding box in X and Y; null for no alignment.</param>
    protected BaseSketchObject(Shape shape, Angle rotation = default, Alignment? align = null)
        : this(() => shape, rotation, align)
    {
    }

    // A sketch object whose faces are made as its constructor's step: what making and aligning them warns is the object's
    private protected BaseSketchObject(Func<Shape> shape, Angle rotation = default, Alignment? align = null)
        : this(new Deferred<(ShapeList<Face> Faces, Transform3D Moved)>(() => Prepare(shape(), rotation.Degrees, align)), rotation)
    {
    }

    private BaseSketchObject(Deferred<(ShapeList<Face> Faces, Transform3D Moved)> prepared, Angle rotation)
        : base(() => TopoUtil.MakeCompoundOf(prepared.Make().Faces.Select(f => (Shape)f)))
    {
        Rotation = rotation;
        MadeFromNothing();
        // The alignment and turn moved the faces from where the constructor worked out what it keeps (a polygon's points, a
        // slot's centre), so those are read through them too (decision 3121)
        BuiltMoved(prepared.Made.Moved);
    }

    // The faces aligned and turned, and the transformation that did it
    private static (ShapeList<Face> Faces, Transform3D Moved) Prepare(Shape obj, double rotation, Alignment? align)
    {
        var bounds = obj.BoxWithWarnings();
        RefuseNoArea(obj, bounds);
        var moved = new Transform3D();
        if (align is { } a)
        {
            var offset = bounds.AlignmentOffset(TwoAxes(a));
            var aligned = Placement.Translation(offset);
            obj = obj.Moved(aligned);
            if (offset.X != 0 || offset.Y != 0 || offset.Z != 0)
                moved = aligned.Transform;
        }
        if (rotation == 0)
            return (obj.Faces(), moved);
        var turned = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(rotation));
        return (obj.Moved(turned).Faces(), turned.Transform.Multiplied(moved));
    }

    // The width under which the box's faces are measured: a hundred times the confusion tolerance, as the kernel's
    // primitives are checked under 1e-5 (decision 2029), so an ordinary sketch costs only the box its alignment reads
    private const double Small = 1e-5;

    // Kerf: a face narrower than the confusion tolerance on average, twice its area over its perimeter, has sides that
    // coincide within the tolerance, and no area to speak of: an ellipse 1e-12 across, a trapezoid or rectangle 1e-8 high, a
    // circle of 1e-12. The validity check passes them (each edge is fine on its own), so they were successes; now they
    // fail carrying the face, as a primitive too small to be valid does (decisions 1742, 2029 and 2059)
    private static void RefuseNoArea(Shape obj, BoundingBox bounds)
    {
        if (bounds.IsEmpty)
            return;
        double[] sizes = [bounds.Size.X, bounds.Size.Y, bounds.Size.Z];
        Array.Sort(sizes);
        if (sizes[1] >= Small)
            return;
        foreach (var face in obj.Faces())
        {
            double perimeter = face.Edges().Sum(e => e.Length);
            double width = perimeter > 0 ? 2 * face.Area / perimeter : 0;
            if (width < Tolerances.Linear)
                throw Failures.Wrong(face, Diagnostic.Error(ModelingDiagnostics.ConstructionFailed,
                    $"The face is {Formatting.Number(width)} wide on average (twice its area over its perimeter), under the tolerance of {Formatting.Number(Tolerances.Linear)}: its sides coincide and it has no area."));
        }
    }

    /// <summary>An alignment on X and Y only, as build123d's sketches take it.</summary>
    internal static Alignment TwoAxes(Alignment a) => a.Count == 1 ? new Alignment(a[0]!.Value, a[0]!.Value) : a.Count == 3 ? new Alignment(a[0]!.Value, a[1]!.Value) : a;

    /// <summary>The rotation applied, about Z.</summary>
    public Angle Rotation { get; }

    /// <summary>A centred alignment in X and Y, the default of most sketch objects.</summary>
    internal static readonly Alignment Centered = new Alignment(Align.Center, Align.Center);
}

/// <summary>A circle, or a sector of one; centred by default.</summary>
public class Circle : BaseSketchObject
{
    // Before D3, the public Face.Revolve, which only this class used
    /// <summary>An edge revolved through <paramref name="angle"/> about an axis.</summary>
    private static Face RevolvedFace(Edge profile, Angle angle, Axis3D axis)
    {
        var ax1 = axis;
        // On a copy of the profile, as build123d revolves (BRepPrimAPI_MakeRevol with copy)
        var revolved = Failures.Get(Kerf.Construction.Sweeps.Revolve(profile, ax1, angle, copyProfile: true), () => "revolve");
        return (Face)revolved.Shape;
    }

    /// <summary>
    /// <see cref="Circle"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Circle&gt;</c> holds only a Circle, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Circle> Make(double radius, Angle? sweepAngle = null, Alignment? align = null) =>
        Failures.Try(() => new Circle(radius, sweepAngle, align));

    /// <summary>A circle of a radius; <paramref name="sweepAngle"/> below 360 makes a sector.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="radius"/> isn't above 0 and finite.</exception>
    public Circle(double radius, Angle? sweepAngle = null, Alignment? align = null)
        : base(() => Built(radius, sweepAngle).Plainly("a whole circle", sweepAngle is null, radius), Angle.FromDegrees(0), align ?? Centered)
    {
        (Radius, SweepAngle, Align) = (radius, sweepAngle ?? Angle.FromDegrees(360.0), TwoAxes(align ?? Centered));
    }

    // A radius a circle can't have, refused before anything is built (decision 3034): one of 0 makes no face, which the
    // face builder said as "the wires don't lie in one plane". Never a value
    private static Face? Checked(double radius) =>
        radius > 0 && double.IsFinite(radius) ? null
            : throw new LayerArgumentOutOfRangeException(nameof(radius), radius, $"A circle's radius must be above 0 and finite; it was {radius}.");

    private static Face Built(double radius, Angle? sweepAngle)
    {
        var sweep = sweepAngle is { } given ? SweptAngle.Degrees(given, nameof(sweepAngle), "A circle's sector") : 360.0;
        return Checked(radius) ?? Failures.Building(() => "circle", () => BuildShape(radius, sweep));
    }

    private static Face BuildShape(double radius, double arcSize) =>
        arcSize == 360.0 ? FaceExtensions.MakeFromWires(ShapeBuilders.CircleWire(radius), null, null) : RevolvedFace(ShapeBuilders.LineEdge(new Point3D(radius, 0, 0), new Point3D(0, 0, 0)), Angle.FromDegrees(arcSize), Axis3D.ZAxis);

    /// <summary>The radius.</summary>
    public double Radius { get; }

    /// <summary>The angular size.</summary>
    public Angle SweepAngle { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>An ellipse of an x and y radius; centred by default.</summary>
public class Ellipse : BaseSketchObject
{
    // Before D3, the public Wire.MakeEllipse, which only this class used
    /// <summary>An ellipse centred on the plane's origin (default XY); an arc is closed with a line unless <paramref name="closed"/> is false.</summary>
    /// <remarks>Left null, <paramref name="startAngle"/> 360° (2π radians), <paramref name="endAngle"/> 360° (2π radians).</remarks>
    private static Wire EllipseWire(double xRadius, double yRadius, Frame3D? plane = null, Angle? startAngle = null, Angle? endAngle = null,
                                   AngularDirection angularDirection = AngularDirection.Counterclockwise, bool closed = true)
    {
        var ellipse = ShapeBuilders.EllipticalEdge(xRadius, yRadius, plane, Angle.FromDegrees((startAngle?.Degrees ?? 360.0)), Angle.FromDegrees((endAngle?.Degrees ?? 360.0)), angularDirection);
        if ((startAngle?.Degrees ?? 360.0) != (endAngle?.Degrees ?? 360.0) && closed)
            return WireExtensions.MakeWireOrEmpty([ellipse, ShapeBuilders.LineEdge(ellipse.EndPoint(), ellipse.StartPoint())]);
        return WireExtensions.MakeWireOrEmpty([ellipse]);
    }

    /// <summary>
    /// <see cref="Ellipse"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Ellipse&gt;</c> holds only an Ellipse, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Ellipse> Make(double xRadius, double yRadius, Angle rotation = default, Alignment? align = null) =>
        Failures.Try(() => new Ellipse(xRadius, yRadius, rotation, align));

    /// <summary>An ellipse, rotated by <paramref name="rotation"/>.</summary>
    public Ellipse(double xRadius, double yRadius, Angle rotation = default, Alignment? align = null)
        : base(() => Failures.Building(() => "ellipse", () => FaceExtensions.MakeFromWires(EllipseWire(xRadius, yRadius), null, null)).Plainly("an ellipse", xRadius, yRadius), rotation, align ?? Centered)
    {
        (XRadius, YRadius, Align) = (xRadius, yRadius, TwoAxes(align ?? Centered));
    }

    /// <summary>The radius along X.</summary>
    public double XRadius { get; }

    /// <summary>The radius along Y.</summary>
    public double YRadius { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>
/// A polygon through points; not aligned by default. In algebra mode the points' order sets the face's normal:
/// counter-clockwise points face up.
/// </summary>
public class Polygon : BaseSketchObject
{
    /// <summary>
    /// <see cref="Polygon"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Polygon&gt;</c> holds only a Polygon, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Polygon> Make(IEnumerable<Point3D> points, Angle rotation = default, Alignment? align = null) =>
        Failures.Try(() => new Polygon(points, rotation, align));

    /// <summary>A polygon through the points.</summary>
    public Polygon(IEnumerable<Point3D> points, Angle rotation = default, Alignment? align = null)
        : this(points.ToList(), rotation, align) { }

    /// <summary>
    /// <see cref="Polygon"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Polygon&gt;</c> holds only a Polygon, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Polygon> Make(params Point3D[] points) =>
        Failures.Try(() => new Polygon(points));

    /// <summary>A polygon through the points.</summary>
    public Polygon(params Point3D[] points) : this((IEnumerable<Point3D>)points) { }

    private Polygon(List<Point3D> pts, Angle rotation, Alignment? align)
        : base(() => Failures.Building(() => "polygon", () => Reasons.Said(ModelingDiagnostics.ConstructionFailed,
                   // Three points or fewer can make a face of no width that the kernel takes; more are looked into once it fails
                   () => pts.Count <= 3 && Reasons.NoPolygon(pts) is { } why ? throw new LayerArgumentException(why) : FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire(pts), null, null), () => Reasons.NoPolygon(pts))), rotation,
               align ?? new Alignment(Kerf.Modeling.Align.None, Kerf.Modeling.Align.None))
    {
        (_points, Align) = (pts, TwoAxes(align ?? new Alignment(Kerf.Modeling.Align.None, Kerf.Modeling.Align.None)));
    }

    private readonly List<Point3D> _points;

    /// <summary>
    /// The vertices, in order, where they are: as given, moved by the polygon's alignment and turn and by every move,
    /// locate and mirror of it since (decision 3120).
    /// </summary>
    public IReadOnlyList<Point3D> Points => SinceBuilt is null ? _points : [.. _points.Select(SinceBuiltPoint)];

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>A rectangle of a width (along X) and height (along Y); centred by default.</summary>
public class Rectangle : BaseSketchObject
{
    /// <summary>
    /// <see cref="Rectangle"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Rectangle&gt;</c> holds only a Rectangle, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Rectangle> Make(double width, double height, Angle rotation = default, Alignment? align = null) =>
        Failures.Try(() => new Rectangle(width, height, rotation, align));

    /// <summary>A rectangle, rotated by <paramref name="rotation"/>.</summary>
    public Rectangle(double width, double height, Angle rotation = default, Alignment? align = null)
        : base(() => Failures.Building(() => "rectangle", () => BuildShape(width, height)).Plainly("a rectangle", width, height), rotation, align ?? Centered)
    {
        (Width, Height, Align) = (width, height, TwoAxes(align ?? Centered));
    }

    // A size that isn't positive is refused, as a box's is, where the kernel made a face that isn't valid and reported
    // success (decisions 1742 and 2008)
    private static Face BuildShape(double width, double height) =>
        width > 0 && height > 0
            ? ShapeBuilders.RectangleFace(width, height)
            : throw Failures.Expected(DiagnosticCode.InvalidArgument,
                                      $"rectangle {Formatting.Number(width)} × {Formatting.Number(height)} failed: The value must be a positive number.");

    /// <summary>The size along X.</summary>
    public double Width { get; }

    /// <summary>The size along Y (build123d's <c>rectangle_height</c>).</summary>
    public double Height { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>A rectangle with its corners filleted to a radius; centred by default.</summary>
public class RectangleRounded : BaseSketchObject
{
    /// <summary>
    /// <see cref="RectangleRounded"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;RectangleRounded&gt;</c> holds only a RectangleRounded, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<RectangleRounded> Make(double width, double height, double radius, Angle rotation = default, Alignment? align = null) =>
        Failures.Try(() => new RectangleRounded(width, height, radius, rotation, align));

    /// <summary>
    /// A rounded rectangle; a radius of 0 gives a plain rectangle, and one of half the smaller side round ends (of a square,
    /// a circle).
    /// </summary>
    /// <exception cref="ArgumentException">The radius is negative.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: the width or height is less than twice the radius; or the rectangle
    /// couldn't be made (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public RectangleRounded(double width, double height, double radius, Angle rotation = default, Alignment? align = null)
        : base(() => BuildShape(width, height, radius), rotation, align ?? Centered)
    {
        (Width, Height, Radius, Align) = (width, height, radius, TwoAxes(align ?? Centered));
    }

    private static Face BuildShape(double width, double height, double radius)
    {
        if (radius < 0)
            throw new LayerArgumentException($"The radius must not be negative, not {Formatting.Number(radius)}.", nameof(radius));
        return Failures.Building(() => "rounded rectangle", () =>
        {
            var face = ShapeBuilders.RectangleFace(width, height);
            // Half the smaller side, to rounding, is the limit and makes a slot, or of a square a circle (decision 87607)
            var most = Math.Min(width, height) / 2;
            if (!(radius <= most + Tolerances.Linear / 2))
                throw Failures.Expected(ModelingDiagnostics.NoSolution,
                    $"A rectangle {Formatting.Number(width)} by {Formatting.Number(height)} can't have corners of radius {Formatting.Number(radius)}: give at most {Formatting.Number(most)}, half its smaller side.");
            if (radius > 0 && radius >= most - Tolerances.Linear / 2)
                return RoundEnded(width, height);
            // A radius of 0 is the rectangle, which the 2D fillet refuses (decision 1999)
            return radius == 0 ? face : face.Fillet2DOrThrow(radius, face.Vertices());
        });
    }

    // Rounded by half its smaller side: a circle, or two lines with half circles between
    private static Face RoundEnded(double width, double height)
    {
        var r = Math.Min(width, height) / 2;
        if (Math.Abs(width - height) <= Tolerances.Linear)
            return FaceExtensions.MakeFromWires(ShapeBuilders.CircleWire(r), null, null);
        // Made along X, anticlockwise from the lower left; a taller one is turned a quarter
        var half = Math.Max(width, height) / 2 - r;
        Point3D P(double x, double y) => width > height ? new Point3D(x, y, 0) : new Point3D(-y, x, 0);
        return FaceExtensions.MakeFromWires(WireExtensions.MakeWireOrEmpty([
            ShapeBuilders.LineEdge(P(-half, -r), P(half, -r)), ShapeBuilders.ThreePointArcEdge(P(half, -r), P(half + r, 0), P(half, r)),
            ShapeBuilders.LineEdge(P(half, r), P(-half, r)), ShapeBuilders.ThreePointArcEdge(P(-half, r), P(-half - r, 0), P(-half, -r))]), null, null);
    }

    /// <summary>The size along X.</summary>
    public double Width { get; }

    /// <summary>The size along Y.</summary>
    public double Height { get; }

    /// <summary>The corner radius.</summary>
    public double Radius { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>
/// A regular polygon of a radius and side count: <c>majorRadius</c> makes the radius that of the circumscribed
/// circle (through the vertices), else of the inscribed one (touching the sides). Centred by default.
/// </summary>
public class RegularPolygon : BaseSketchObject
{
    /// <summary>
    /// <see cref="RegularPolygon"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;RegularPolygon&gt;</c> holds only a RegularPolygon, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<RegularPolygon> Make(double radius, int sideCount, bool radiusToCorners = true, Angle rotation = default,
                                              Alignment? align = null) =>
        Failures.Try(() => new RegularPolygon(radius, sideCount, radiusToCorners, rotation, align));

    /// <summary>A regular polygon, its first vertex at <paramref name="rotation"/>.</summary>
    /// <exception cref="ArgumentException">Fewer than three sides.</exception>
    public RegularPolygon(double radius, int sideCount, bool radiusToCorners = true, Angle rotation = default, Alignment? align = null)
        : base(() => BuildShape(radius, sideCount, radiusToCorners, rotation.Degrees, TwoAxes(align ?? Centered)), Angle.FromDegrees(0), null)
    {
        Radius = radiusToCorners ? radius : radius / Math.Cos(Math.PI / sideCount);
        Apothem = Radius * Math.Cos(Math.PI / sideCount);
        SideCount = sideCount;
        Align = TwoAxes(align ?? Centered);
    }

    private static Face BuildShape(double radius, int sideCount, bool majorRadius, double rotation, Alignment align)
    {
        if (sideCount < 3)
            throw new LayerArgumentException($"RegularPolygon must have at least three sides, not {sideCount}");
        return Failures.Building(() => "regular polygon", () => Build(radius, sideCount, majorRadius, rotation, align));
    }

    private static Face Build(double radius, int sideCount, bool majorRadius, double rotation, Alignment align)
    {
        Checks.Size(radius, "A regular polygon's radius");
        var rad = majorRadius ? radius : radius / Math.Cos(Math.PI / sideCount);
        var pts = Enumerable.Range(0, sideCount + 1)
            .Select(i => new Point3D(rad * Math.Cos(i * 2 * Math.PI / sideCount + rotation * Constants.DegToRad),
                                    rad * Math.Sin(i * 2 * Math.PI / sideCount + rotation * Constants.DegToRad), 0)).ToList();
        var byX = pts.OrderBy(p => p.X).ToList();
        var byY = pts.OrderBy(p => p.Y).ToList();
        var offset = align.Offset(new Point3D(byX[0].X, byY[0].Y, 0), new Point3D(byX[^1].X, byY[^1].Y, 0), new Point3D(0, 0, 0));
        return FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire(pts.Select(p => p + offset)), null, null);
    }

    /// <summary>The radius of the circumscribed circle (the major radius).</summary>
    public double Radius { get; }

    /// <summary>The radius of the inscribed circle (the minor radius).</summary>
    public double Apothem { get; }

    /// <summary>The number of sides.</summary>
    public int SideCount { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

internal static class Slots
{
    /// <summary>Refuses a slot of no width across (its <c>height</c>), before anything is built.</summary>
    internal static void Width(double height)
    {
        if (!(height > 0) || !double.IsFinite(height))
            throw new LayerArgumentOutOfRangeException(nameof(height), height, $"A slot needs a width: its height, the size across it, must be above 0 and finite; it was {Formatting.Number(height)}.");
    }
}

/// <summary>A slot along a centre line (any edge or wire: an arc, a line, a spline, …) of a height (its width across).</summary>
public class SlotCurve : BaseSketchObject
{
    /// <summary>
    /// <see cref="SlotCurve"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;SlotCurve&gt;</c> holds only a SlotCurve, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<SlotCurve> Make(IShape1D curve, double height, Angle rotation = default) =>
        Failures.Try(() => new SlotCurve(curve, height, rotation));

    /// <summary>
    /// A slot round a curve: all within half of <paramref name="height"/> of it. Round a closed curve it is a ring, with the
    /// middle left open where the slot is too narrow to reach across it.
    /// </summary>
    public SlotCurve(IShape1D curve, double height, Angle rotation = default)
        : base(() => { Slots.Width(height); return Failures.Building(() => "slot", () => BuildShape(curve, height)); }, rotation, null)
    {
        (_curve, Height) = (curve, height);
    }

    private readonly IShape1D _curve;

    private static Face BuildShape(IShape1D curve, double height)
    {
        var line = TopoUtil.AsWire(curve);
        var outer = TopoUtil.AsWire(line.Offset2D(height / 2));
        return FaceExtensions.MakeFromWires(outer, line.IsClosed ? Middle(line, height) : null, null);
    }

    // What a slot round a closed curve leaves open in the middle (decision 87604): the curve offset inwards, in several
    // pieces where the slot meets itself across a waist, and none where it reaches all the way across
    private static List<Wire> Middle(Wire line, double height)
    {
        try
        {
            return [TopoUtil.AsWire(line.Offset2D(-height / 2))];
        }
        catch (Exception e) when (OneD.PiecesOf(e) is not null)
        {
            return OneD.PiecesOf(e)!;
        }
    }

    /// <summary>The centre line, where it is: moved with the slot by its turn and every move, locate and mirror since
    /// (decision 3120).</summary>
    public IShape1D Curve => SinceBuiltCurve(_curve);

    /// <summary>The width across the slot.</summary>
    public double Height { get; }
}

/// <summary>A slot from its centre and the centre of one end arc, symmetric about the centre.</summary>
public class SlotCenterPoint : BaseSketchObject
{
    /// <summary>
    /// <see cref="SlotCenterPoint"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;SlotCenterPoint&gt;</c> holds only a SlotCenterPoint, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<SlotCenterPoint> Make(Point3D center, Point3D point, double height, Angle rotation = default) =>
        Failures.Try(() => new SlotCenterPoint(center, point, height, rotation));

    /// <summary>A slot of a height (its width across).</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: the centre and point coincide; or the slot couldn't be made
    /// (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public SlotCenterPoint(Point3D center, Point3D point, double height, Angle rotation = default)
        : base(() => { Slots.Width(height); return Failures.Building(() => "slot", () => BuildShape(center, point, height)); }, rotation, null)
    {
        (_slotCenter, _point, Height) = (center, point, height);
    }

    private readonly Point3D _slotCenter, _point;

    private static Face BuildShape(Point3D center, Point3D point, double height)
    {
        var halfLine = point - center;
        if (!(halfLine.Magnitude > Constants.Tolerance))
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"The slot's center and the center of its end arc are {Formatting.Number(halfLine.Magnitude)} apart, too short to make its straight sides: more than {Formatting.Number(Constants.Tolerance)} is needed (a Circle is a slot of no length).");
        var wires = OneD.EdgesToWires(((IEnumerable<Edge>)[ShapeBuilders.LineEdge(point, center), ShapeBuilders.LineEdge(center, center - halfLine)]).Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);
        return FaceExtensions.MakeFromWires((Wire)wires[0].Offset2D(height / 2), null, null);
    }

    /// <summary>The centre of the slot, where it is: moved with the slot by its turn and every move, locate and mirror
    /// since (decision 3120).</summary>
    public Point3D SlotCenter => SinceBuiltPoint(_slotCenter);

    /// <summary>The centre of one end arc, where it is (as <see cref="SlotCenter"/>).</summary>
    public Point3D Point => SinceBuiltPoint(_point);

    /// <summary>The width across the slot.</summary>
    public double Height { get; }
}

/// <summary>A slot from the distance between the centres of its end arcs; a circle when that is zero.</summary>
public class SlotCenterToCenter : BaseSketchObject
{
    /// <summary>
    /// <see cref="SlotCenterToCenter"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;SlotCenterToCenter&gt;</c> holds only a SlotCenterToCenter, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<SlotCenterToCenter> Make(double centerSeparation, double height, Angle rotation = default) =>
        Failures.Try(() => new SlotCenterToCenter(centerSeparation, height, rotation));

    /// <summary>A slot of a height (its width across).</summary>
    /// <exception cref="ArgumentException">The separation is negative.</exception>
    public SlotCenterToCenter(double centerSeparation, double height, Angle rotation = default)
        : base(() => BuildShape(centerSeparation, height), rotation, null)
    {
        (CenterSeparation, Height) = (centerSeparation, height);
    }

    private static Face BuildShape(double separation, double height)
    {
        if (!(separation >= 0))
            throw new LayerArgumentException($"The centre separation must be positive, not {Formatting.Number(separation)}.");
        Slots.Width(height);
        return Failures.Building(() => "slot", () => Build(separation, height));
    }

    private static Face Build(double separation, double height)
    {
        // A separation the kernel can't hold apart makes edges with no curve, which it let out as its own fault before unit
        // MOB: the layer's failure, said first (decision 3034)
        if (separation > 0 && separation / 2 <= Constants.Tolerance)
            throw Failures.Expected(ModelingDiagnostics.ConstructionFailed,
                $"The center separation {Formatting.Number(separation)} is too short to make the slot's straight sides: more than {Formatting.Number(2 * Constants.Tolerance)}, or 0 for a circle.");
        if (separation > 0)
            return FaceExtensions.MakeFromWires((Wire)WireExtensions.MakeWireOrEmpty([ShapeBuilders.LineEdge(new Point3D(-separation / 2, 0, 0), new Point3D(0, 0, 0)),
                                            ShapeBuilders.LineEdge(new Point3D(0, 0, 0), new Point3D(separation / 2, 0, 0))]).Offset2D(height / 2), null, null);
        return new Circle(height / 2).SingleFace();
    }

    /// <summary>The distance between the centres of the end arcs.</summary>
    public double CenterSeparation { get; }

    /// <summary>The width across the slot.</summary>
    public double Height { get; }
}

/// <summary>A slot of an overall width and height; a circle when they are equal. Centred by default.</summary>
public class SlotOverall : BaseSketchObject
{
    /// <summary>
    /// <see cref="SlotOverall"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;SlotOverall&gt;</c> holds only a SlotOverall, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<SlotOverall> Make(double width, double height, Angle rotation = default, Alignment? align = null) =>
        Failures.Try(() => new SlotOverall(width, height, rotation, align));

    /// <summary>A slot <paramref name="width"/> long overall and <paramref name="height"/> across, turned by <paramref name="rotation"/> about Z.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: the width is less than the height; or the slot couldn't be made
    /// (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public SlotOverall(double width, double height, Angle rotation = default, Alignment? align = null)
        : base(() => { Slots.Width(height); return Failures.Building(() => "slot", () => BuildShape(width, height)); }, rotation, align ?? Centered)
    {
        (Width, Height) = (width, height);
    }

    private static Face BuildShape(double width, double height)
    {
        // As wide as it is high, to rounding, it is a circle
        if (Math.Abs(width - height) <= Math.Min(Checks.Hair * height, 2 * Constants.Tolerance))
            return new Circle(width / 2).SingleFace();
        if (!(width >= height))
            throw Failures.Expected(ModelingDiagnostics.NoSolution, $"Slot requires that width > height. Got: width={Formatting.Number(width)}, height={Formatting.Number(height)}");
        if ((width - height) / 2 <= Constants.Tolerance)
            throw Failures.Expected(ModelingDiagnostics.ConstructionFailed,
                $"A slot {Formatting.Number(width)} by {Formatting.Number(height)} is too short to make its straight sides, {Formatting.Number(width - height)} long: more than {Formatting.Number(2 * Constants.Tolerance)}, or a width equal to the height for a circle.");
        return FaceExtensions.MakeFromWires((Wire)WireExtensions.MakeWireOrEmpty([ShapeBuilders.LineEdge(new Point3D(-width / 2 + height / 2, 0, 0), new Point3D(0, 0, 0)),
                                        ShapeBuilders.LineEdge(new Point3D(0, 0, 0), new Point3D(width / 2 - height / 2, 0, 0))]).Offset2D(height / 2), null, null);
    }

    /// <summary>The overall width.</summary>
    public double Width { get; }

    /// <summary>The width across the slot.</summary>
    public double Height { get; }
}

/// <summary>
/// A superellipse ("squircle") of a width, height and order: order 1 is a diamond, 2 an ellipse, and higher orders
/// approach a rectangle. Centred by default.
/// </summary>
public class Superellipse : BaseSketchObject
{
    /// <summary>
    /// <see cref="Superellipse"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Superellipse&gt;</c> holds only a Superellipse, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Superellipse> Make(double width, double height, double exponent = 4, int pointCount = 16, Angle rotation = default,
                                            Alignment? align = null) =>
        Failures.Try(() => new Superellipse(width, height, exponent, pointCount, rotation, align));

    /// <summary>
    /// A superellipse: a rhombus of order 1, an ellipse of order 2, nearer a rectangle the higher the order. Of any other
    /// order each quadrant is a spline through <paramref name="pointCount"/> points of it, or through as many more as keep
    /// it near.
    /// </summary>
    /// <remarks>
    /// The spline through the points asked for is kept while it strays no more than 1% of its half sides; past that (order 5
    /// or so, with the usual 16 points) points are added where it strays, until it is within 0.001%.
    /// </remarks>
    /// <exception cref="ArgumentException">The order isn't positive and finite, or there are fewer than 2 points.</exception>
    public Superellipse(double width, double height, double exponent = 4, int pointCount = 16, Angle rotation = default, Alignment? align = null)
        : base(() => BuildShape(width, height, exponent, pointCount), rotation, align ?? Centered)
    {
        (Width, Height, Exponent, PointCount, Align) = (width, height, exponent, pointCount, TwoAxes(align ?? Centered));
    }

    private static Face BuildShape(double width, double height, double order, int pointCount)
    {
        if (!(order > 0) || !double.IsFinite(order))
            throw new LayerArgumentException($"A superellipse's exponent (its order) must be above 0 and finite; it was {Formatting.Number(order)}.");
        if (pointCount < 2)
            throw new LayerArgumentOutOfRangeException(nameof(pointCount), pointCount, $"A superellipse's quadrant needs at least 2 points, its ends; it was given {pointCount}.");
        return Failures.Building(() => "superellipse", () => Build(width, height, order, pointCount));
    }

    private static Face Build(double width, double height, double order, int pointCount)
    {
        Checks.Size(width, "A superellipse's width");
        Checks.Size(height, "A superellipse's height");
        Edge topRight;
        if (order == 1)
            topRight = ShapeBuilders.LineEdge(new Point3D(width / 2, 0, 0), new Point3D(0, height / 2, 0));
        else if (order == 2)
            topRight = ShapeBuilders.EllipticalEdge(width / 2, height / 2, startAngle: Angle.FromDegrees(0), endAngle: Angle.FromDegrees(90));
        else
        {
            var points = new List<Point3D> { new(width / 2, 0.0, 0) };
            for (int i = 1; i < pointCount - 1; i++)
            {
                var t = i * Math.PI / pointCount / 2;
                double c = Math.Cos(t), s = Math.Sin(t);
                var x = Math.Pow(Math.Abs(c), 2 / order) * width * Math.CopySign(1, c) / 2;
                var y = Math.Pow(Math.Abs(s), 2 / order) * height * Math.CopySign(1, s) / 2;
                points.Add(new Point3D(x, y, 0));
            }
            points.Add(new Point3D(0.0, height / 2, 0));
            var spline = ShapeBuilders.SplineCurve(points);
            topRight = Strays(spline, width / 2, height / 2, order, Kept, out _) <= Kept
                ? EdgeExtensions.FromCurve(spline)
                : Refined(width / 2, height / 2, order, pointCount);
        }
        var topLeft = topRight.Mirrored(Frame3D.YZ).Reversed();
        return FaceExtensions.MakeFromWires(WireExtensions.MakeWireOrEmpty([topRight, topLeft, topLeft.Mirrored(Frame3D.XZ).Reversed(), topRight.Mirrored(Frame3D.XZ).Reversed()]), null, null);
    }

    // How far a quadrant's spline may stray, as a part of the half sides: as asked for, and with points added
    private const double Kept = 1e-2, Wanted = 1e-5;

    // The quadrant through more points than asked for (decision 87606). They were spread by the ellipse's angle, which leaves
    // a high order few at its corner: at order 100 the spline cut it off, 7.4 out on 20 x 10. They go in where it strays,
    // halving the angle from the middle between two, and its ends lie along the sides, as the curve's do. It is made of half
    // sides 1 and stretched, which a B-spline's poles take exactly: fitted 100 x 1 it ran back along its long side
    private static Edge Refined(double a, double b, double order, int pointCount)
    {
        pointCount = Math.Max(pointCount, 3);
        var angles = Enumerable.Range(0, pointCount).Select(i => i * Math.PI / 2 / (pointCount - 1)).ToList();
        Point3D At(double angle)
        {
            var k = On(Math.Cos(angle), Math.Sin(angle), order);
            return new Point3D(angle >= Math.PI / 2 ? 0 : k * Math.Cos(angle), angle <= 0 ? 0 : k * Math.Sin(angle), 0);
        }
        // Below order 1 the sides are hollow, and meet the axes along them
        Vector3D?[] ends = order > 1 ? [new Vector3D(0, 1, 0), new Vector3D(-1, 0, 0)] : [new Vector3D(-1, 0, 0), new Vector3D(0, 1, 0)];
        while (true)
        {
            var points = angles.ConvertAll(At);
            var spline = ShapeBuilders.SplineCurve(points, ends);
            var strays = Strays(spline, 1, 1, order, Wanted, out var astray);
            // Each knot is one of the points
            var split = astray.Where(i => i < points.Count - 1 && points[i].DistanceTo(points[i + 1]) > 5e-6).ToHashSet();
            if (split.Count == 0 || angles.Count > 5000)
                return strays <= Kept
                    ? EdgeExtensions.FromCurve(new BSplineCurve3D([.. spline.ControlPoints.Select(p => new Point3D(a * p.X, b * p.Y, 0))],
                                                                  [.. spline.Knots], [.. spline.Multiplicities], spline.Degree))
                    : throw Failures.Expected(ModelingDiagnostics.SplineFailed,
                        $"A superellipse of order {Formatting.Number(order)}, {Formatting.Number(2 * a)} by {Formatting.Number(2 * b)}, can't be followed by a spline: the nearest strays by {Formatting.Number(strays * 100)}% of its half sides. Give an order nearer 2, or a RectangleRounded.");
            var more = new List<double>(angles.Count + split.Count);
            for (int i = 0; i < angles.Count; i++)
            {
                more.Add(angles[i]);
                if (split.Contains(i))
                    more.Add((angles[i] + angles[i + 1]) / 2);
            }
            angles = more;
        }
    }

    // How far (x, y), of the curve of half sides 1, is to be stretched from the middle to lie on it: (xⁿ + yⁿ) to the -1/n,
    // the larger taken out so that a high power doesn't come to nothing
    private static double On(double x, double y, double order)
    {
        var (large, less) = (Math.Max(Math.Abs(x), Math.Abs(y)), Math.Min(Math.Abs(x), Math.Abs(y)));
        return 1 / (large * Math.Pow(1 + Math.Pow(less / large, order), 1 / order));
    }

    // The furthest a quadrant's spline lies from the curve, and the spans between its knots in which that is past the limit:
    // measured with the half sides 1, from the middle, as is how far it runs back, for x only falls along it and y only rises
    private static double Strays(BSplineCurve3D spline, double a, double b, double order, double limit, out HashSet<int> astray)
    {
        astray = [];
        double most = 0, lastX = 1, lastY = 0;
        const int steps = 8;
        var knots = spline.Knots;
        for (int k = 0; k < knots.Count - 1; k++)
            for (int i = 1; i <= steps; i++)
            {
                var p = spline.Evaluate(knots[k] + (knots[k + 1] - knots[k]) * i / steps);
                var (x, y) = (p.X / a, p.Y / b);
                var off = Math.Max(Math.Abs(1 - On(x, y, order)) * Math.Sqrt(x * x + y * y), Math.Max(x - lastX, lastY - y));
                (lastX, lastY) = (Math.Min(lastX, x), Math.Max(lastY, y));
                most = Math.Max(most, off);
                if (off > limit)
                    astray.Add(k);
            }
        return most;
    }

    /// <summary>The width.</summary>
    public double Width { get; }

    /// <summary>The height (build123d's <c>height_</c>).</summary>
    public double Height { get; }

    /// <summary>The order (build123d's <c>order</c>).</summary>
    public double Exponent { get; }

    /// <summary>The number of points per quadrant.</summary>
    public int PointCount { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>
/// A trapezoid of a major (bottom) width, a height and its bottom interior angles (symmetric if only the left is given).
/// Centred by default.
/// </summary>
public class Trapezoid : BaseSketchObject
{
    /// <summary>
    /// <see cref="Trapezoid"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Trapezoid&gt;</c> holds only a Trapezoid, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Trapezoid> Make(double width, double height, Angle leftSideAngle, Angle? rightSideAngle = null, Angle rotation = default,
                                         Alignment? align = null) =>
        Failures.Try(() => new Trapezoid(width, height, leftSideAngle, rightSideAngle, rotation, align));

    /// <summary>A trapezoid with these bottom interior angles; <paramref name="rightSideAngle"/> defaults to the left one.</summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: the angles bring the top or bottom to less than nothing; or the
    /// trapezoid couldn't be made (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public Trapezoid(double width, double height, Angle leftSideAngle, Angle? rightSideAngle = null, Angle rotation = default,
                     Alignment? align = null)
        : base(() => Failures.Building(() => "trapezoid", () => BuildShape(width, height, leftSideAngle.Degrees, rightSideAngle?.Degrees is { } r && r != 0 ? r : leftSideAngle.Degrees)),
               rotation, align ?? Centered)
    {
        (Width, Height, LeftSideAngle, RightSideAngle, Align) =
            (width, height, leftSideAngle, rightSideAngle is { } r2 && r2.Degrees != 0 ? r2 : leftSideAngle, TwoAxes(align ?? Centered));
    }

    private static Face BuildShape(double width, double height, double left, double right)
    {
        Checks.Size(width, "A trapezoid's width");
        Checks.Size(height, "A trapezoid's height");
        // The tangent has a period of half a turn, so an angle past that made the trapezoid of another
        if (!(left > 0 && left < 180 && right > 0 && right < 180))
            throw Failures.Expected(ModelingDiagnostics.NoSolution, $"A trapezoid's bottom angles, inside it, must be between 0° and 180°; they were {Formatting.Number(left)}° and {Formatting.Number(right)}°.");
        var reductionLeft = left == 90 ? 0 : height / Math.Tan(left * Constants.DegToRad);
        var reductionRight = right == 90 ? 0 : height / Math.Tan(right * Constants.DegToRad);
        double topLeft = width / 2, topRight = width / 2, botLeft = width / 2, botRight = width / 2;
        if (reductionLeft > 0)
            topLeft -= reductionLeft;
        else
            botLeft += reductionLeft;
        if (reductionRight > 0)
            topRight -= reductionRight;
        else
            botRight += reductionRight;
        if (botLeft + botRight < 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "Trapezoid bottom invalid - change angles");
        if (topLeft + topRight < 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "Trapezoid top invalid - change angles");
        Point3D[] pts = [new(-botLeft, -height / 2, 0), new(botRight, -height / 2, 0), new(topRight, height / 2, 0), new(-topLeft, height / 2, 0), new(-botLeft, -height / 2, 0)];
        return FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire(pts), null, null);
    }

    /// <summary>The major (bottom) width.</summary>
    public double Width { get; }

    /// <summary>The height.</summary>
    public double Height { get; }

    /// <summary>The bottom left interior angle.</summary>
    public Angle LeftSideAngle { get; }

    /// <summary>The bottom right interior angle.</summary>
    public Angle RightSideAngle { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>
/// A triangle from one side length and any two other sides or interior angles: each angle is opposite the side of the same
/// letter, side a along the bottom and b on the right, counter-clockwise. Centred on its vertices' average; not aligned by
/// default.
/// </summary>
public class Triangle : BaseSketchObject
{
    /// <summary>
    /// <see cref="Triangle"/> as a result rather than an exception (decision 3037): the sketch, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Triangle&gt;</c> holds only a Triangle, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Triangle> Make(double? sideA = null, double? sideB = null, double? sideC = null, Angle? angleA = null, Angle? angleB = null,
                                        Angle? angleC = null, Alignment? align = null, Angle rotation = default) =>
        Failures.Try(() => new Triangle(sideA, sideB, sideC, angleA, angleB, angleC, align, rotation));

    /// <summary>A triangle; give one side and two other values.</summary>
    /// <exception cref="ArgumentException">One length and two other values weren't given.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.NoSolution"/>: no triangle has these values, or two do; or the triangle couldn't be
    /// made (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public Triangle(double? sideA = null, double? sideB = null, double? sideC = null, Angle? angleA = null, Angle? angleB = null, Angle? angleC = null,
                    Alignment? align = null, Angle rotation = default)
        : this(Solve(sideA, sideB, sideC, angleA?.Degrees, angleB?.Degrees, angleC?.Degrees), align, rotation) { }

    private Triangle((double a, double b, double c, double angleA, double angleB, double angleC) t, Alignment? align, Angle rotation)
        : base(() => Failures.Building(() => "triangle", () => BuildShape(t)), rotation, align)
    {
        (SideA, SideB, SideC) = (t.a, t.b, t.c);
        (AngleA, AngleB, AngleC) = (Angle.FromDegrees(t.angleA * Constants.RadToDeg), Angle.FromDegrees(t.angleB * Constants.RadToDeg), Angle.FromDegrees(t.angleC * Constants.RadToDeg));   // in degrees, as given; the same .Degrees bits
        var edges = Edges();
        var edgeA = Side(edges, t.a, null);
        var edgeB = Side(edges, t.b, edgeA);
        var edgeC = edges.First(e => e != edgeA && e != edgeB);
        var vertexA = edgeB.FindCommonVertex(edgeC) ?? throw new InvalidOperationException("A triangle's sides B and C share no vertex.");
        var vertexB = edgeA.FindCommonVertex(edgeC) ?? throw new InvalidOperationException("A triangle's sides A and C share no vertex.");
        var vertexC = edgeA.FindCommonVertex(edgeB) ?? throw new InvalidOperationException("A triangle's sides A and B share no vertex.");
        // Kept as places in the shape's edges and vertices, which a move or mirror keeps in order, so each is found in the
        // triangle where it is now (decision 3120)
        (_edgeA, _edgeB, _edgeC) = (IndexIn(edges, edgeA), IndexIn(edges, edgeB), IndexIn(edges, edgeC));
        var vertices = Vertices();
        (_vertexA, _vertexB, _vertexC) = (IndexIn(vertices, vertexA), IndexIn(vertices, vertexB), IndexIn(vertices, vertexC));
    }

    private readonly int _edgeA, _edgeB, _edgeC, _vertexA, _vertexB, _vertexC;

    private static int IndexIn<T>(ShapeList<T> shapes, T shape) where T : struct, IShape<T>
    {
        for (int i = 0; i < shapes.Count; i++)
            if (shapes[i].AsShape().IsSame(shape.AsShape()))
                return i;
        throw new InvalidOperationException("A triangle's side or corner isn't in its shape.");
    }

    // The edge of a side's length: the first within the tolerance, as build123d finds it, or else the nearest, as a
    // large triangle's lengths can differ from the solver's by more (decision 1999)
    private static Edge Side(ShapeList<Edge> edges, double length, Edge? other)
    {
        var candidates = edges.Where(e => other is not { } o || e != o).ToList();
        foreach (var e in candidates)
            if (Math.Abs(e.Length - length) < Constants.Tolerance)
                return e;
        return candidates.MinBy(e => Math.Abs(e.Length - length));
    }

    private static (double, double, double, double, double, double) Solve(double? a, double? b, double? c, double? angleA, double? angleB, double? angleC)
    {
        double?[] all = [a, b, c, angleA, angleB, angleC];
        if (a is null && b is null && c is null || all.Count(v => v is null) != 3)
            throw new LayerArgumentException("Give one length and two other values.");
        double? Rad(double? deg) => deg * Constants.DegToRad;
        return Failures.Building(() => "triangle", () => TriangleSolver.Solve(a, b, c, Rad(angleA), Rad(angleB), Rad(angleC)));
    }

    private static Face BuildShape((double a, double b, double c, double angleA, double angleB, double angleC) t)
    {
        var triangle = FaceExtensions.MakeFromWires(ShapeBuilders.PolygonWire([new Point3D(0, 0, 0), new Point3D(t.a, 0, 0), new Vector3D(t.c, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(t.angleB * Constants.RadToDeg)).ToPoint()]), null, null);
        // A side under the tolerance joins its corners, and the face has two edges (decision 2029)
        if (triangle.Edges().Count != 3)
            throw Failures.Expected(ModelingDiagnostics.ConstructionFailed, $"A side is too short to make: the triangle has {triangle.Edges().Count} edges, not 3.");
        var center = triangle.Vertices().Aggregate(Vector3D.Zero, (sum, v) => sum + v.Point.ToVector()) * (1.0 / 3);
        return triangle.Moved(Placement.Translation(-center));
    }

#pragma warning disable CS1591 // The triangle's sides, angles (in degrees), edges and vertices, by letter
    public double SideA { get; }
    public double SideB { get; }
    public double SideC { get; }
    public Angle AngleA { get; }
    public Angle AngleB { get; }
    public Angle AngleC { get; }
    public Edge EdgeA => Edges()[_edgeA];
    public Edge EdgeB => Edges()[_edgeB];
    public Edge EdgeC => Edges()[_edgeC];
    public Vertex VertexA => Vertices()[_vertexA];
    public Vertex VertexB => Vertices()[_vertexB];
    public Vertex VertexC => Vertices()[_vertexC];
#pragma warning restore CS1591
}

/// <summary>
/// A port of Steven Byrnes' trianglesolver (MIT): the sides and angles (radians) of a triangle from any three, one of them a
/// side, by the laws of sines and cosines. An ambiguous side-side-angle case is an error, as with its "forbid" flag.
/// </summary>
internal static class TriangleSolver
{
    internal static (double a, double b, double c, double angleA, double angleB, double angleC) Solve(double? a, double? b, double? c, double? angleA, double? angleB, double? angleC)
    {
        double?[] sides = [a, b, c];
        double?[] angles = [angleA, angleB, angleC];
        if (sides.Concat(angles).Count(x => x is not null) != 3)
            throw new LayerArgumentException("Must provide exactly 3 inputs");
        if (sides.All(x => x is null))
            throw new LayerArgumentException("Must provide at least 1 side length");
        if (sides.Concat(angles).Any(x => x is <= 0) || angles.Any(x => x >= Math.PI))
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "No such triangle");
        int known = sides.Count(x => x is not null);
        if (known == 3)
            return Sss(a!.Value, b!.Value, c!.Value);
        if (known == 2)
        {
            if (a is { } a1 && angleA is { } angleA1 && b is { } b1) return Ssa(a1, b1, angleA1);
            if (a is { } a2 && angleA is { } angleA2 && c is { } c2) { var (x, y, z, angleX, angleY, angleZ) = Ssa(a2, c2, angleA2); return (x, z, y, angleX, angleZ, angleY); }
            if (b is { } b3 && angleB is { } angleB3 && a is { } a3) { var (x, y, z, angleX, angleY, angleZ) = Ssa(b3, a3, angleB3); return (y, x, z, angleY, angleX, angleZ); }
            if (b is { } b4 && angleB is { } angleB4 && c is { } c4) { var (x, y, z, angleX, angleY, angleZ) = Ssa(b4, c4, angleB4); return (z, x, y, angleZ, angleX, angleY); }
            if (c is { } c5 && angleC is { } angleC5 && a is { } a5) { var (x, y, z, angleX, angleY, angleZ) = Ssa(c5, a5, angleC5); return (y, z, x, angleY, angleZ, angleX); }
            if (c is { } c6 && angleC is { } angleC6 && b is { } b6) { var (x, y, z, angleX, angleY, angleZ) = Ssa(c6, b6, angleC6); return (z, y, x, angleZ, angleY, angleX); }
            if (a is { } a7 && b is { } b7 && angleC is { } angleC7) return Sas(a7, b7, angleC7);
            if (b is { } b8 && c is { } c8 && angleA is { } angleA8) { var (x, y, z, angleX, angleY, angleZ) = Sas(b8, c8, angleA8); return (z, x, y, angleZ, angleX, angleY); }
            if (c is { } c9 && a is { } a9 && angleB is { } angleB9) { var (x, y, z, angleX, angleY, angleZ) = Sas(c9, a9, angleB9); return (y, z, x, angleY, angleZ, angleX); }
        }
        // One side and two angles
        double aa = angleA ?? Math.PI - angleB!.Value - angleC!.Value;
        double bb = angleB ?? Math.PI - aa - angleC!.Value;
        double cc = angleC ?? Math.PI - aa - bb;
        if (aa <= 0 || bb <= 0 || cc <= 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "No such triangle");
        if (c is { } cs)
            return Aaas(aa, bb, cc, cs);
        if (a is { } asd)
        {
            var (x, y, z, angleX, angleY, angleZ) = Aaas(bb, cc, aa, asd);
            return (z, x, y, angleZ, angleX, angleY);
        }
        {
            var (x, y, z, angleX, angleY, angleZ) = Aaas(cc, aa, bb, b!.Value);
            return (y, z, x, angleY, angleZ, angleX);
        }
    }

    private static (double, double, double, double, double, double) Aaas(double angleD, double angleE, double angleF, double f) =>
        (f * Math.Sin(angleD) / Math.Sin(angleF), f * Math.Sin(angleE) / Math.Sin(angleF), f, angleD, angleE, angleF);

    private static (double, double, double, double, double, double) Sss(double d, double e, double f)
    {
        if (!(d + e > f && e + f > d && f + d > e))
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "No such triangle");
        var angleF = Math.Acos((d * d + e * e - f * f) / (2 * d * e));
        var angleE = Math.Acos((d * d + f * f - e * e) / (2 * d * f));
        return (d, e, f, Math.PI - angleF - angleE, angleE, angleF);
    }

    private static (double, double, double, double, double, double) Sas(double d, double e, double angleF) =>
        Sss(d, e, Math.Sqrt(d * d + e * e - 2 * d * e * Math.Cos(angleF)));

    private static (double, double, double, double, double, double) Ssa(double d, double e, double angleD)
    {
        var sinE = Math.Sin(angleD) * e / d;
        double angleE;
        if (TopologyUtils.IsCloseB(sinE, 1, absTol: 0))
            angleE = Math.PI / 2;
        else
        {
            if (!(sinE < 1))
                throw Failures.Expected(ModelingDiagnostics.NoSolution, "No such triangle");
            var acute = Math.Asin(sinE);
            var obtuse = Math.PI - acute;
            bool acuteValid = 0 < Math.PI - angleD - acute && Math.PI - angleD - acute < Math.PI;
            bool obtuseValid = 0 < Math.PI - angleD - obtuse && Math.PI - angleD - obtuse < Math.PI;
            if (acuteValid && obtuseValid)
                throw Failures.Expected(ModelingDiagnostics.NoSolution, "Two different triangles fit this description");
            if (!acuteValid && !obtuseValid)
                throw Failures.Expected(ModelingDiagnostics.NoSolution, "No such triangle");
            angleE = acuteValid ? acute : obtuse;
        }
        var angleF = Math.PI - angleD - angleE;
        var (e2, f2, d2, angleE2, angleF2, angleD2) = Aaas(angleE, angleF, angleD, d);
        return (d2, e2, f2, angleD2, angleE2, angleF2);
    }
}
