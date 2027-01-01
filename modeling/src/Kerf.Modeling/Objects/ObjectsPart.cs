using Kerf.Healing;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// The base of the part objects (<see cref="Box"/>, <see cref="Cylinder"/>, …): a part made from a solid, aligned and then
/// placed.
/// </summary>
public abstract class BasePartObject : Part
{
    /// <summary>A part object from a solid (or part), aligned by its bounding box and then placed.</summary>
    /// <param name="part">The solid to make the object of.</param>
    /// <param name="placement">Where to put the object once aligned: a rigid placement, which may turn and move it; null for
    /// none. The object's own shape is moved by it, so it is the object's <c>Placement</c>, and <c>new Box(…, placement: p)</c>
    /// is <c>p * new Box(…)</c> (decision 3058).</param>
    /// <param name="align">How to align the solid's bounding box with the origin; null for no alignment.</param>
    protected BasePartObject(Shape part, Placement? placement = null, Alignment? align = null)
        : base(() => Prepare(part, placement, align))
    {
        MadeFromNothing();
    }

    // A part object whose solid is made as its constructor's step: what making and aligning it warns is the object's
    private protected BasePartObject(Func<Shape> part, Placement? placement = null, Alignment? align = null)
        : base(() => Prepare(part(), placement, align))
    {
        MadeFromNothing();
    }

    private static Shape Prepare(Shape part, Placement? placement, Alignment? align)
    {
        if (align is { } a)
            part = part.Moved(Placement.Translation(part.BoxWithWarnings().AlignmentOffset(a)));
        // Don't add extra layers of compound
        Shape made = part.TryAs<Compound>(out _) ? part : TopoUtil.MakeCompound([part]);
        // After the alignment, the object's own shape is moved, so its placement is the one given, datum and all: the
        // object is that placement times the object made without it. The identity (no datum) moves nothing
        return placement is { IsIdentity: false } p ? made.Moved(p) : made;
    }

    /// <summary>A centred alignment on all three axes, the default of most part objects.</summary>
    internal static readonly Alignment Centered = new Alignment(Align.Center, Align.Center, Align.Center);
}

/// <summary>A box of a length (along X), width (along Y) and height (along Z); centred by default.</summary>
public class Box : BasePartObject
{
    /// <summary>
    /// <see cref="Box"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Box&gt;</c> holds only a Box, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Box> Make(double length, double width, double height, Placement? placement = null, Alignment? align = null) =>
        Failures.Try(() => new Box(length, width, height, placement, align));

    /// <summary>A box; <paramref name="align"/> defaults to centred.</summary>
    public Box(double length, double width, double height, Placement? placement = null, Alignment? align = null)
        : base(() => Failures.Building(() => "box", () => ShapeBuilders.BoxSolid(length, width, height)).Plainly("a box", length, width, height), placement, align ?? Centered)
    {
        (Length, Width, Height) = (length, width, height);
    }

    /// <summary>The size along X.</summary>
    public double Length { get; }

    /// <summary>The size along Y.</summary>
    public double Width { get; }

    /// <summary>The size along Z (build123d's <c>box_height</c>).</summary>
    public double Height { get; }
}

/// <summary>A full or partial cone of a bottom and top radius (which may be zero) and a height; centred by default.</summary>
public class Cone : BasePartObject
{
    /// <summary>
    /// <see cref="Cone"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Cone&gt;</c> holds only a Cone, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Cone> Make(double bottomRadius, double topRadius, double height, Angle? sweepAngle = null, Placement? placement = null,
                                    Alignment? align = null) =>
        Failures.Try(() => new Cone(bottomRadius, topRadius, height, sweepAngle, placement, align));

    /// <summary>A cone; <paramref name="sweepAngle"/> is its angular size.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public Cone(double bottomRadius, double topRadius, double height, Angle? sweepAngle = null, Placement? placement = null,
                Alignment? align = null)
        : base(() => bottomRadius == 0 && topRadius == 0
                   ? throw new LayerArgumentException("A cone of radii 0 and 0 is a line: one of its radii must be above 0.")
                   : Failures.Building(() => "cone", () => ShapeBuilders.ConeSolid(bottomRadius, topRadius, height, angle: Angle.FromDegrees((sweepAngle?.Degrees ?? 360))))
                       .Plainly(ShapeBuilders.IsWhole(sweepAngle) ? "a whole cone" : "part of a cone",
                                // Pointed, it is no sharper than one in a hundred
                                Math.Min(bottomRadius, topRadius) > 0 || Math.Max(bottomRadius, topRadius) >= 0.01 * height,
                                (bottomRadius == 0 ? topRadius : bottomRadius) * ShapeBuilders.Spread(sweepAngle), (topRadius == 0 ? bottomRadius : topRadius) * ShapeBuilders.Spread(sweepAngle),
                                Math.Max(bottomRadius, topRadius), height), placement, align ?? Centered)
    {
        (BottomRadius, TopRadius, Height, SweepAngle, Align) = (bottomRadius, topRadius, height, sweepAngle ?? Angle.FromDegrees(360), align ?? Centered);
    }

    /// <summary>The bottom radius.</summary>
    public double BottomRadius { get; }

    /// <summary>The top radius.</summary>
    public double TopRadius { get; }

    /// <summary>The height (build123d's <c>cone_height</c>).</summary>
    public double Height { get; }

    /// <summary>The angular size.</summary>
    public Angle SweepAngle { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>A full or partial cylinder of a radius and height; centred by default.</summary>
public class Cylinder : BasePartObject
{
    /// <summary>
    /// <see cref="Cylinder"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Cylinder&gt;</c> holds only a Cylinder, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Cylinder> Make(double radius, double height, Angle? sweepAngle = null, Placement? placement = null, Alignment? align = null) =>
        Failures.Try(() => new Cylinder(radius, height, sweepAngle, placement, align));

    /// <summary>A cylinder; <paramref name="sweepAngle"/> is its angular size.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public Cylinder(double radius, double height, Angle? sweepAngle = null, Placement? placement = null, Alignment? align = null)
        : base(() => Failures.Building(() => "cylinder", () => ShapeBuilders.CylinderSolid(radius, height, angle: Angle.FromDegrees((sweepAngle?.Degrees ?? 360))))
                       .Plainly(ShapeBuilders.IsWhole(sweepAngle) ? "a whole cylinder" : "part of a cylinder", radius, radius * ShapeBuilders.Spread(sweepAngle), height), placement, align ?? Centered)
    {
        (Radius, Height, SweepAngle, Align) = (radius, height, sweepAngle ?? Angle.FromDegrees(360), align ?? Centered);
    }

    /// <summary>The radius.</summary>
    public double Radius { get; }

    /// <summary>The height (build123d's <c>cylinder_height</c>).</summary>
    public double Height { get; }

    /// <summary>The angular size.</summary>
    public Angle SweepAngle { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>A full or partial sphere of a radius; centred by default.</summary>
public class Sphere : BasePartObject
{
    /// <summary>
    /// <see cref="Sphere"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Sphere&gt;</c> holds only a Sphere, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="minLatitude"/> -90° (−π/2 radians), <paramref name="maxLatitude"/> 90° (π/2 radians), <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Sphere> Make(double radius, Angle? minLatitude = null, Angle? maxLatitude = null, Angle? sweepAngle = null,
                                      Placement? placement = null, Alignment? align = null) =>
        Failures.Try(() => new Sphere(radius, minLatitude, maxLatitude, sweepAngle, placement, align));

    /// <summary>A sphere from latitude <paramref name="minLatitude"/> to <paramref name="maxLatitude"/>, revolved through <paramref name="sweepAngle"/>.</summary>
    /// <remarks>Left null, <paramref name="minLatitude"/> -90° (−π/2 radians), <paramref name="maxLatitude"/> 90° (π/2 radians), <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public Sphere(double radius, Angle? minLatitude = null, Angle? maxLatitude = null, Angle? sweepAngle = null, Placement? placement = null,
                  Alignment? align = null)
        : base(() => Failures.Building(() => "sphere", () => ShapeBuilders.SphereSolid(radius, minLatitude: Angle.FromDegrees((minLatitude?.Degrees ?? -90)), maxLatitude: Angle.FromDegrees((maxLatitude?.Degrees ?? 90)), sweepAngle: Angle.FromDegrees((sweepAngle?.Degrees ?? 360))))
                       .Plainly(ShapeBuilders.IsWhole(sweepAngle) && minLatitude is null && maxLatitude is null ? "a whole ball" : "part of a ball",
                                radius, radius * ShapeBuilders.Spread(sweepAngle) * ShapeBuilders.Between(minLatitude?.Degrees ?? -90, maxLatitude?.Degrees ?? 90)), placement,
               align ?? Centered)
    {
        (Radius, MinLatitude, MaxLatitude, SweepAngle, Align) = (radius, minLatitude ?? Angle.FromDegrees(-90), maxLatitude ?? Angle.FromDegrees(90), sweepAngle ?? Angle.FromDegrees(360), align ?? Centered);
    }

    /// <summary>The radius.</summary>
    public double Radius { get; }

    /// <summary>The angular size of the bottom hemisphere.</summary>
    public Angle MinLatitude { get; }

    /// <summary>The angular size of the top hemisphere.</summary>
    public Angle MaxLatitude { get; }

    /// <summary>The angle revolved about the pole.</summary>
    public Angle SweepAngle { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>A full or partial torus of a major and minor radius; centred by default.</summary>
public class Torus : BasePartObject
{
    // Before D3, the public Solid.MakeTorus, which only this class used
    /// <summary>A full or partial torus centred on the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="endAngle"/> 360° (2π radians), <paramref name="majorAngle"/> 360° (2π radians).</remarks>
    private static Solid TorusSolid(double majorRadius, double minorRadius, Frame3D? plane = null, Angle startAngle = default,
                                  Angle? endAngle = null, Angle? majorAngle = null) =>
        Failures.Doing(() => $"torus of radii {Formatting.Number(majorRadius)} and {Formatting.Number(minorRadius)}", () =>
        {
            var ax2 = (plane ?? Frame3D.XY);
            var options = new TorusOptions
            {
                MinorStartAngle = startAngle,
                MinorEndAngle = Angle.FromDegrees((endAngle?.Degrees ?? 360)),
                MajorAngle = Angle.FromDegrees((majorAngle?.Degrees ?? 360)),
            };
            return Failures.Get(Solid.Torus(majorRadius, minorRadius, ax2, options), () => "torus").Shape;
        });

    /// <summary>
    /// <see cref="Torus"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Torus&gt;</c> holds only a Torus, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="minorEndAngle"/> 360° (2π radians), <paramref name="majorAngle"/> 360° (2π radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Torus> Make(double majorRadius, double minorRadius, Angle minorStartAngle = default, Angle? minorEndAngle = null,
                                     Angle? majorAngle = null, Placement? placement = null, Alignment? align = null) =>
        Failures.Try(() => new Torus(majorRadius, minorRadius, minorStartAngle, minorEndAngle, majorAngle, placement, align));

    /// <summary>A torus whose minor arc runs from <paramref name="minorStartAngle"/> to <paramref name="minorEndAngle"/>, revolved through <paramref name="majorAngle"/>.</summary>
    /// <remarks>Left null, <paramref name="minorEndAngle"/> 360° (2π radians), <paramref name="majorAngle"/> 360° (2π radians).</remarks>
    public Torus(double majorRadius, double minorRadius, Angle minorStartAngle = default, Angle? minorEndAngle = null, Angle? majorAngle = null,
                 Placement? placement = null, Alignment? align = null)
        : base(() => Failures.Building(() => "torus", () => TorusSolid(majorRadius, minorRadius, startAngle: minorStartAngle, endAngle: Angle.FromDegrees((minorEndAngle?.Degrees ?? 360)),
                                                                   majorAngle: Angle.FromDegrees((majorAngle?.Degrees ?? 360))))
                       // Its tube clear of its own middle: one that reaches it passes through itself
                       .Plainly(ShapeBuilders.IsWhole(majorAngle) ? "a whole ring" : "part of a ring", minorStartAngle.Degrees == 0 && minorEndAngle is null,
                                majorRadius, minorRadius, (majorRadius - minorRadius) * ShapeBuilders.Spread(majorAngle)),
               placement, align ?? Centered)
    {
        (MajorRadius, MinorRadius, MinorStartAngle, MinorEndAngle, MajorAngle, Align) =
            (majorRadius, minorRadius, minorStartAngle, minorEndAngle ?? Angle.FromDegrees(360), majorAngle ?? Angle.FromDegrees(360), align ?? Centered);
    }

    /// <summary>The major radius.</summary>
    public double MajorRadius { get; }

    /// <summary>The minor radius.</summary>
    public double MinorRadius { get; }

    /// <summary>Where the minor arc starts.</summary>
    public Angle MinorStartAngle { get; }

    /// <summary>Where the minor arc ends.</summary>
    public Angle MinorEndAngle { get; }

    /// <summary>The angle the minor arc is revolved through.</summary>
    public Angle MajorAngle { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>
/// A wedge: a near face of <see cref="XSize"/> by <see cref="ZSize"/>, a far face spanning <see cref="TopMinimum"/> to
/// <see cref="TopMaximum"/> in X and Z, and a depth of <see cref="YSize"/>.
/// </summary>
public class Wedge : BasePartObject
{
    // Before D3, the public Solid.MakeWedge, which only this class used
    /// <summary>A wedge on the plane (default XY).</summary>
    private static Solid WedgeSolid(double xSize, double ySize, double zSize, double minimumX, double minimumZ, double maximumX, double maximumZ,
                                  Frame3D? plane = null) =>
        Failures.Doing(() => "wedge", () =>
        {
            var ax2 = (plane ?? Frame3D.XY);
            var options = new WedgeOptions { TopMinimum = (minimumX, minimumZ), TopMaximum = (maximumX, maximumZ) };
            return Failures.Get(Solid.Wedge(xSize, ySize, zSize, options, ax2), () => "wedge").Shape;
        });

    /// <summary>
    /// <see cref="Wedge"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Wedge&gt;</c> holds only a Wedge, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <param name="xSize">The size along X.</param>
    /// <param name="ySize">The size along Y, the height to the top face.</param>
    /// <param name="zSize">The size along Z.</param>
    /// <param name="topMinimum">The top face's corner with the least X and Z.</param>
    /// <param name="topMaximum">The top face's corner with the most X and Z.</param>
    /// <param name="placement">Where to place it: a rigid placement applied after <paramref name="align"/>.</param>
    /// <param name="align">How to align it; centred by default.</param>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Wedge> Make(double xSize, double ySize, double zSize, (double X, double Z) topMinimum, (double X, double Z) topMaximum,
                                     Placement? placement = null, Alignment? align = null) =>
        Failures.Try(() => new Wedge(xSize, ySize, zSize, topMinimum, topMaximum, placement, align));

    /// <summary>
    /// A wedge: a box <paramref name="xSize"/> by <paramref name="ySize"/> by <paramref name="zSize"/> whose top face (at
    /// Y = <paramref name="ySize"/>) is the rectangle from <paramref name="topMinimum"/> to <paramref name="topMaximum"/> in
    /// X and Z, as the kernel's <see cref="WedgeOptions"/> say; centred by default.
    /// </summary>
    /// <param name="xSize">The size along X.</param>
    /// <param name="ySize">The size along Y, the height to the top face.</param>
    /// <param name="zSize">The size along Z.</param>
    /// <param name="topMinimum">The top face's corner with the least X and Z.</param>
    /// <param name="topMaximum">The top face's corner with the most X and Z.</param>
    /// <param name="placement">Where to place it: a rigid placement applied after <paramref name="align"/>.</param>
    /// <param name="align">How to align it; centred by default.</param>
    /// <exception cref="ArgumentException">A size isn't positive.</exception>
    public Wedge(double xSize, double ySize, double zSize, (double X, double Z) topMinimum, (double X, double Z) topMaximum, Placement? placement = null,
                 Alignment? align = null)
        : base(() => BuildShape(xSize, ySize, zSize, topMinimum.X, topMinimum.Z, topMaximum.X, topMaximum.Z), placement, align ?? Centered)
    {
        (XSize, YSize, ZSize, TopMinimum, TopMaximum, Align) = (xSize, ySize, zSize, topMinimum, topMaximum, align ?? Centered);
    }

    private static Solid BuildShape(double xsize, double ysize, double zsize, double xmin, double zmin, double xmax, double zmax)
    {
        if (!(xsize > 0 && ysize > 0 && zsize > 0))
            throw new LayerArgumentException("xsize, ysize & zsize must all be greater than zero");
        // Turned over by no more than rounding, it is a ridge
        if (xmin > xmax && xmin - xmax <= Tolerances.Linear)
            xmax = xmin;
        if (zmin > zmax && zmin - zmax <= Tolerances.Linear)
            zmax = zmin;
        if (xmin > xmax || zmin > zmax)
            throw new LayerArgumentException($"A wedge's top must have its least before its most: along {(xmin > xmax ? "X" : "Z")} it runs from {Formatting.Number(xmin > xmax ? xmin : zmin)} (topMinimum) to {Formatting.Number(xmin > xmax ? xmax : zmax)} (topMaximum).", "topMinimum");
        return Failures.Building(() => "wedge", () => WedgeSolid(xsize, ysize, zsize, xmin, zmin, xmax, zmax))
                       .Plainly("a wedge", ShapeBuilders.OrdinaryWedge(xsize, xmin, xmax, ysize) && ShapeBuilders.OrdinaryWedge(zsize, zmin, zmax, ysize),
                                xsize, ysize, zsize, xmax > xmin ? xmax - xmin : xsize, zmax > zmin ? zmax - zmin : zsize);
    }

    /// <summary>The size along X.</summary>
    public double XSize { get; }

    /// <summary>The size along Y, the height to the top face.</summary>
    public double YSize { get; }

    /// <summary>The size along Z.</summary>
    public double ZSize { get; }

    /// <summary>The top face's corner with the least X and Z.</summary>
    public (double X, double Z) TopMinimum { get; }

    /// <summary>The top face's corner with the most X and Z.</summary>
    public (double X, double Z) TopMaximum { get; }

    /// <summary>How it is placed relative to its bounding box on each axis, as it was built.</summary>
    public Alignment Align { get; }
}

/// <summary>
/// The convex solid enclosing a set of points (their convex hull), with one planar face for each flat side; not aligned
/// by default.
/// </summary>
/// <remarks>
/// Points closer than <see cref="Constants.Tolerance"/> count as one, and a corner within that distance of the hull of
/// the others is left out, so the solid is within that distance of the exact hull. Points within 5e-8 of a flat side's
/// plane are on it.
/// </remarks>
public class ConvexPolyhedron : BasePartObject
{
    /// <summary>
    /// The convex hull of the points as a solid, one planar face for each flat side: <see cref="ConvexPolyhedron"/>, as
    /// a result rather than an exception (decisions 1996, 2008 and 3037).
    /// </summary>
    /// <param name="points">The points; those closer than <see cref="Constants.Tolerance"/> count as one.</param>
    /// <param name="placement">Where to place it: a rigid placement applied after <paramref name="align"/>.</param>
    /// <param name="align">How to align it; by default it isn't.</param>
    /// <returns>
    /// The polyhedron, or the failure <see cref="ModelingDiagnostics.HullFailed"/> saying why: the hull has no volume, a
    /// coordinate isn't finite, or the solid wasn't valid (then carrying it on that error, among its <c>Shapes</c>: a
    /// <c>Result&lt;ConvexPolyhedron&gt;</c> can't hold a solid that isn't one, decision 3037).
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="points"/> is null.</exception>
    public static Result<ConvexPolyhedron> Make(IEnumerable<Point3D> points, Placement? placement = null, Alignment? align = null)
    {
        LayerArgumentNullException.ThrowIfNull(points);
        // The constructor's failure, a ModelingException, is the result's (decision 2008)
        return Failures.Try(() => new ConvexPolyhedron(points, placement, align));
    }

    /// <summary>The convex hull of the points.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="points"/> is null.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.HullFailed"/>: the hull has no volume (fewer than four distinct points, or all of them
    /// on one line or in one plane, to within <see cref="Constants.Tolerance"/>), or a coordinate isn't finite. The message
    /// says which. <see cref="Make"/> gives the same as a result.
    /// </exception>
    public ConvexPolyhedron(IEnumerable<Point3D> points, Placement? placement = null, Alignment? align = null)
        : base(() => BuildShape(points ?? throw new LayerArgumentNullException(nameof(points))), placement, align ?? Kerf.Modeling.Align.None)
    {
    }

    private static Shape BuildShape(IEnumerable<Point3D> points) => Failures.Building(() => "convex polyhedron", () => Build(points));

    private static Shape Build(IEnumerable<Point3D> points)
    {
        ConvexHull3D.Hull hull;
        try
        {
            hull = ConvexHull3D.Sides(points);
        }
        catch (ArgumentException e)
        {
            throw Failures.Expected(ModelingDiagnostics.HullFailed, e.Message, inner: e);
        }
        // The faces share their corners and edges as built, so nothing is sewn
        var polygons = hull.Sides.Select(s => (new Plane3D(s.Origin, new Direction3D(s.Normal)), s.Corners));
        var shell = Failures.Get(Shell.FromPolygons(hull.Points, polygons), () => "convex polyhedron: shell");
        var solid = SolidExtensions.MakeSolid(shell);
        var report = solid.Validate();
        if (!report.IsValid || solid.Volume <= 0)
            throw Failures.Invalid(solid, report, "The convex polyhedron");
        return solid;
    }
}

/// <summary>
/// The base of the hole objects: tools of a given depth, to cut from a part placed at a placement (<c>part - at * hole</c>).
/// A hole right through a part needs the part, so is <see cref="Operations.CutHole"/>,
/// <see cref="Operations.CutCounterBoreHole"/> or <see cref="Operations.CutCounterSinkHole"/>.
/// </summary>
/// <remarks>
/// build123d's holes go through the builder's part when given no depth; Kerf has no builders, so its hole objects always
/// take a depth, and the operations that cut into a part take the part.
/// </remarks>
public abstract class BaseHole : BasePartObject
{
    private protected BaseHole(Func<Shape> part, Alignment? align) : base(part, null, align) { }
}

/// <summary>A counterbored hole: a hole of <c>radius</c>, and a counterbore of a larger radius and a depth.</summary>
public class CounterBoreHole : BaseHole
{
    /// <summary>
    /// <see cref="CounterBoreHole"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;CounterBoreHole&gt;</c> holds only a CounterBoreHole, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<CounterBoreHole> Make(double radius, double counterBoreRadius, double counterBoreDepth, double depth) =>
        Failures.Try(() => new CounterBoreHole(radius, counterBoreRadius, counterBoreDepth, depth));

    /// <summary>
    /// A counterbored hole down from the origin to <paramref name="depth"/>, its counterbore's cylinder reaching as far
    /// above. For one right through a part, use <see cref="Operations.CutCounterBoreHole"/> with no depth.
    /// </summary>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.HoleFailed"/>: the counterbore is no wider than the hole or as deep, or a size isn't
    /// above 0, as <see cref="Operations.CutCounterBoreHole"/> has it (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public CounterBoreHole(double radius, double counterBoreRadius, double counterBoreDepth, double depth)
        : base(() =>
        {
            HoleChecks.CounterBore(radius, counterBoreRadius, counterBoreDepth, depth);
            return Failures.Building(() => "counterbored hole", () => BuildShape(radius, counterBoreRadius, counterBoreDepth, depth));
        }, null)
    {
        (Radius, CounterBoreRadius, CounterBoreDepth, HoleDepth) = (radius, counterBoreRadius, counterBoreDepth, depth);
    }

    private static Shape BuildShape(double radius, double counterBoreRadius, double counterBoreDepth, double depth) =>
        ShapeBuilders.CylinderSolid(radius, depth, Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1)))
            .Fuse(ShapeBuilders.CylinderSolid(counterBoreRadius, counterBoreDepth + depth, Frame3D.At(new Point3D(0, 0, -counterBoreDepth))));

#pragma warning disable CS1591 // The constructor's parameters
    public double Radius { get; }
    public double CounterBoreRadius { get; }
    public double CounterBoreDepth { get; }
    public double HoleDepth { get; }
#pragma warning restore CS1591
}

/// <summary>A countersunk hole: a hole of <c>radius</c>, and a countersink of a larger radius and a cone angle.</summary>
public class CounterSinkHole : BaseHole
{
    /// <summary>
    /// <see cref="CounterSinkHole"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;CounterSinkHole&gt;</c> holds only a CounterSinkHole, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <remarks>Left null, <paramref name="counterSinkAngle"/> 82° (1.431169987 radians).</remarks>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<CounterSinkHole> Make(double radius, double counterSinkRadius, double depth, Angle? counterSinkAngle = null) =>
        Failures.Try(() => new CounterSinkHole(radius, counterSinkRadius, depth, counterSinkAngle));

    /// <summary>
    /// A countersunk hole down from the origin to <paramref name="depth"/>, a cylinder of the countersink's radius
    /// reaching as far above. For one right through a part, use <see cref="Operations.CutCounterSinkHole"/> with no depth.
    /// </summary>
    /// <remarks>The countersink is a cone to its tip, or cut off flat at <paramref name="depth"/> where that is less, as in a
    /// thin plate. Left null, <paramref name="counterSinkAngle"/> 82° (1.431169987 radians).</remarks>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.HoleFailed"/>: the countersink is no wider than the hole, its angle isn't between 0° and 180°, or a size isn't above 0, as
    /// <see cref="Operations.CutCounterSinkHole"/> has it (<see cref="Make"/> gives the same as a result).
    /// </exception>
    public CounterSinkHole(double radius, double counterSinkRadius, double depth, Angle? counterSinkAngle = null)
        : base(() =>
        {
            var angle = counterSinkAngle ?? Angle.FromDegrees(82);
            HoleChecks.CounterSink(radius, counterSinkRadius, angle, depth);
            return Failures.Building(() => "countersunk hole", () => BuildShape(radius, counterSinkRadius, depth, angle.Degrees));
        }, null)
    {
        (Radius, CounterSinkRadius, HoleDepth, CounterSinkAngle) = (radius, counterSinkRadius, depth, counterSinkAngle ?? Angle.FromDegrees(82));
    }

    private static Shape BuildShape(double radius, double counterSinkRadius, double depth, double angle)
    {
        var coneHeight = counterSinkRadius / Math.Tan(angle / 2.0 * Constants.DegToRad);
        var down = Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1));
        var sink = HoleChecks.Sink(counterSinkRadius, coneHeight, depth, down);
        var above = ShapeBuilders.CylinderSolid(counterSinkRadius, depth);
        // Cut off before it narrows to the hole, the countersink is all there is
        return depth < coneHeight && HoleChecks.SinkFloor(counterSinkRadius, coneHeight, depth) >= radius - Constants.Tolerance
            ? sink.Fuse(above)
            : ShapeBuilders.CylinderSolid(radius, depth, down).Fuse(sink, above);
    }

#pragma warning disable CS1591 // The constructor's parameters
    public double Radius { get; }
    public double CounterSinkRadius { get; }
    public double HoleDepth { get; }
    public Angle CounterSinkAngle { get; }
#pragma warning restore CS1591
}

/// <summary>A hole of a radius and depth.</summary>
public class Hole : BaseHole
{
    /// <summary>
    /// <see cref="Hole"/> as a result rather than an exception (decision 3037): the part, or the failure its constructor
    /// would throw as a <see cref="ModelingException"/>, with the same error. A shape the failure carries (one made but
    /// not valid) is on that error, among its <c>Shapes</c>: a <c>Result&lt;Hole&gt;</c> holds only a Hole, so
    /// <c>TryGetInvalid</c> is false (decision 3037); the constructor's <see cref="ModelingException"/> keeps it.
    /// </summary>
    /// <exception cref="ArgumentException">An argument is wrong on its own, as for the constructor.</exception>
    public static Result<Hole> Make(double radius, double depth) =>
        Failures.Try(() => new Hole(radius, depth));

    /// <summary>
    /// A hole at the origin, cutting <paramref name="depth"/> down and as far up, as build123d's does (so it clears a
    /// curved face it starts on). For one right through a part, use <see cref="Operations.CutHole"/> with no depth.
    /// </summary>
    public Hole(double radius, double depth)
        : base(() => Failures.Building(() => "hole", () => ShapeBuilders.CylinderSolid(radius, 2 * depth, Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1)))),
               Centered)
    {
        (Radius, HoleDepth) = (radius, 2 * depth);
    }

    /// <summary>The radius.</summary>
    public double Radius { get; }

    /// <summary>The depth of the cylinder cut: twice the depth given.</summary>
    public double HoleDepth { get; }
}

