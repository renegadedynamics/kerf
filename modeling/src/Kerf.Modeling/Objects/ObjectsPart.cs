using Kerf.Healing;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// The base of the part objects (<see cref="Box"/>, <see cref="Cylinder"/>, …): a part made from a solid, aligned and then
/// rotated.
/// </summary>
public abstract class BasePartObject : Part
{
    /// <summary>A part object from a solid (or part), aligned by its bounding box and then rotated.</summary>
    /// <param name="part">The solid to make the object of.</param>
    /// <param name="rotation">Angles to rotate it about X, Y and Z.</param>
    /// <param name="align">How to align the solid's bounding box with the origin; null for no alignment.</param>
    protected BasePartObject(Shape part, Rotation? rotation = null, Alignment? align = null)
        : base(Prepare(part, rotation, align))
    {
        Rotation = rotation ?? new Rotation();
        MadeFromNothing();
    }

    private static Shape Prepare(Shape part, Rotation? rotation, Alignment? align)
    {
        if (align is { } a)
            part = part.Moved(new Location(part.BoxWithWarnings().AlignmentOffset(a)));
        var rotated = rotation is not null && rotation != new Rotation() ? part.Moved(rotation) : part;
        // Don't add extra layers of compound
        return rotated.TryAs<Compound>(out _) ? rotated : TopoUtil.MakeCompound([rotated]);
    }

    /// <summary>The rotation applied to the object.</summary>
    public Rotation Rotation { get; }

    /// <summary>A centred alignment on all three axes, the default of most part objects.</summary>
    internal static readonly Alignment Centered = new Alignment(Align.Center, Align.Center, Align.Center);
}

/// <summary>A box of a length (along X), width (along Y) and height (along Z); centred by default.</summary>
public class Box : BasePartObject
{
    /// <summary>A box; <paramref name="align"/> defaults to centred.</summary>
    public Box(double length, double width, double height, Rotation? rotation = null, Alignment? align = null)
        : base(Failures.Building(() => "box", () => Solid.MakeBox(length, width, height)), rotation, align ?? Centered)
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
    /// <summary>A cone; <paramref name="sweepAngle"/> is its angular size.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public Cone(double bottomRadius, double topRadius, double height, Angle? sweepAngle = null, Rotation? rotation = null,
                Alignment? align = null)
        : base(Failures.Building(() => "cone", () => Solid.MakeCone(bottomRadius, topRadius, height, angle: Angle.FromDegrees((sweepAngle?.Degrees ?? 360)))), rotation, align ?? Centered)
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
    /// <summary>A cylinder; <paramref name="sweepAngle"/> is its angular size.</summary>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public Cylinder(double radius, double height, Angle? sweepAngle = null, Rotation? rotation = null, Alignment? align = null)
        : base(Failures.Building(() => "cylinder", () => Solid.MakeCylinder(radius, height, angle: Angle.FromDegrees((sweepAngle?.Degrees ?? 360)))), rotation, align ?? Centered)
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
    /// <summary>A sphere from latitude <paramref name="minLatitude"/> to <paramref name="maxLatitude"/>, revolved through <paramref name="sweepAngle"/>.</summary>
    /// <remarks>Left null, <paramref name="minLatitude"/> -90° (−π/2 radians), <paramref name="maxLatitude"/> 90° (π/2 radians), <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public Sphere(double radius, Angle? minLatitude = null, Angle? maxLatitude = null, Angle? sweepAngle = null, Rotation? rotation = null,
                  Alignment? align = null)
        : base(Failures.Building(() => "sphere", () => Solid.MakeSphere(radius, minLatitude: Angle.FromDegrees((minLatitude?.Degrees ?? -90)), maxLatitude: Angle.FromDegrees((maxLatitude?.Degrees ?? 90)), sweepAngle: Angle.FromDegrees((sweepAngle?.Degrees ?? 360)))), rotation,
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
    /// <summary>A torus whose minor arc runs from <paramref name="minorStartAngle"/> to <paramref name="minorEndAngle"/>, revolved through <paramref name="majorAngle"/>.</summary>
    /// <remarks>Left null, <paramref name="minorEndAngle"/> 360° (2π radians), <paramref name="majorAngle"/> 360° (2π radians).</remarks>
    public Torus(double majorRadius, double minorRadius, Angle minorStartAngle = default, Angle? minorEndAngle = null, Angle? majorAngle = null,
                 Rotation? rotation = null, Alignment? align = null)
        : base(Failures.Building(() => "torus", () => Solid.MakeTorus(majorRadius, minorRadius, startAngle: minorStartAngle, endAngle: Angle.FromDegrees((minorEndAngle?.Degrees ?? 360)),
                                                                   majorAngle: Angle.FromDegrees((majorAngle?.Degrees ?? 360)))),
               rotation, align ?? Centered)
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
/// A wedge: a near face of <c>xsize</c> by <c>zsize</c>, a far face spanning <c>xmin</c> to
/// <c>xmax</c> and <c>zmin</c> to <c>zmax</c>, and a depth of <c>ysize</c>.
/// </summary>
public class Wedge : BasePartObject
{
    /// <summary>A wedge; centred by default.</summary>
    /// <exception cref="ArgumentException">A size isn't positive.</exception>
    public Wedge(double xSize, double ySize, double zSize, double minimumX, double minimumZ, double maximumX, double maximumZ, Rotation? rotation = null,
                 Alignment? align = null)
        : base(Make(xSize, ySize, zSize, minimumX, minimumZ, maximumX, maximumZ), rotation, align ?? Centered)
    {
        (XSize, YSize, ZSize, XMin, ZMin, XMax, ZMax, Align) = (xSize, ySize, zSize, minimumX, minimumZ, maximumX, maximumZ, align ?? Centered);
    }

    private static Solid Make(double xsize, double ysize, double zsize, double xmin, double zmin, double xmax, double zmax)
    {
        if (xsize <= 0 || ysize <= 0 || zsize <= 0)
            throw new ArgumentException("xsize, ysize & zsize must all be greater than zero");
        return Failures.Building(() => "wedge", () => Solid.MakeWedge(xsize, ysize, zsize, xmin, zmin, xmax, zmax));
    }

#pragma warning disable CS1591 // The constructor's parameters
    public double XSize { get; }
    public double YSize { get; }
    public double ZSize { get; }
    public double XMin { get; }
    public double ZMin { get; }
    public double XMax { get; }
    public double ZMax { get; }
#pragma warning restore CS1591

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
    /// <summary>The convex hull of the points.</summary>
    /// <exception cref="ArgumentNullException"><paramref name="points"/> is null.</exception>
    /// <exception cref="ModelingException">
    /// <see cref="ModelingDiagnostics.HullFailed"/>: the hull has no volume (fewer than four distinct points, or all of them
    /// on one line or in one plane, to within <see cref="Constants.Tolerance"/>), or a coordinate isn't finite. The message
    /// says which. <see cref="Operations.MakeConvexPolyhedron"/> gives the same as a result.
    /// </exception>
    public ConvexPolyhedron(IEnumerable<Point3D> points, Rotation? rotation = null, Alignment? align = null)
        : base(Make(points ?? throw new ArgumentNullException(nameof(points))), rotation, align ?? Kerf.Modeling.Align.None)
    {
    }

    private static Shape Make(IEnumerable<Point3D> points) => Failures.Building(() => "convex polyhedron", () => Build(points));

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
        var solid = Solid.Make(shell);
        var report = solid.Validate();
        if (!report.IsValid || solid.Volume <= 0)
            throw Failures.Invalid(solid, report, "The convex polyhedron");
        return solid;
    }
}

/// <summary>
/// The base of the hole objects: tools of a given depth, to cut from a part placed at a location (<c>part - at * hole</c>).
/// A hole right through a part needs the part, so is <see cref="Operations.CutHole"/>,
/// <see cref="Operations.CutCounterBoreHole"/> or <see cref="Operations.CutCounterSinkHole"/>.
/// </summary>
/// <remarks>
/// build123d's holes go through the builder's part when given no depth; Kerf has no builders, so its hole objects always
/// take a depth, and the operations that cut into a part take the part.
/// </remarks>
public abstract class BaseHole : BasePartObject
{
    private protected BaseHole(Shape part, Alignment? align) : base(part, null, align) { }
}

/// <summary>A counterbored hole: a hole of <c>radius</c>, and a counterbore of a larger radius and a depth.</summary>
public class CounterBoreHole : BaseHole
{
    /// <summary>
    /// A counterbored hole down from the origin to <paramref name="depth"/>, its counterbore's cylinder reaching as far
    /// above. For one right through a part, use <see cref="Operations.CutCounterBoreHole"/> with no depth.
    /// </summary>
    public CounterBoreHole(double radius, double counterBoreRadius, double counterBoreDepth, double depth)
        : base(Failures.Building(() => "counterbored hole", () => Make(radius, counterBoreRadius, counterBoreDepth, depth)), null)
    {
        (Radius, CounterBoreRadius, CounterBoreDepth, HoleDepth) = (radius, counterBoreRadius, counterBoreDepth, depth);
    }

    private static Shape Make(double radius, double counterBoreRadius, double counterBoreDepth, double depth) =>
        Solid.MakeCylinder(radius, depth, new Plane(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1)))
            .Fuse(Solid.MakeCylinder(counterBoreRadius, counterBoreDepth + depth, new Plane(new Point3D(0, 0, -counterBoreDepth))));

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
    /// A countersunk hole down from the origin to <paramref name="depth"/>, a cylinder of the countersink's radius
    /// reaching as far above. For one right through a part, use <see cref="Operations.CutCounterSinkHole"/> with no depth.
    /// </summary>
    /// <remarks>Left null, <paramref name="counterSinkAngle"/> 82° (1.431169987 radians).</remarks>
    public CounterSinkHole(double radius, double counterSinkRadius, double depth, Angle? counterSinkAngle = null)
        : base(Failures.Building(() => "countersunk hole", () => Make(radius, counterSinkRadius, depth, (counterSinkAngle?.Degrees ?? 82))), null)
    {
        (Radius, CounterSinkRadius, HoleDepth, CounterSinkAngle) = (radius, counterSinkRadius, depth, counterSinkAngle ?? Angle.FromDegrees(82));
    }

    private static Shape Make(double radius, double counterSinkRadius, double depth, double angle)
    {
        var coneHeight = counterSinkRadius / Math.Tan(angle / 2.0 * Constants.DegToRad);
        var down = new Plane(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1));
        return Solid.MakeCylinder(radius, depth, down)
            .Fuse(Solid.MakeCone(counterSinkRadius, 0.0, coneHeight, down), Solid.MakeCylinder(counterSinkRadius, depth));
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
    /// A hole at the origin, cutting <paramref name="depth"/> down and as far up, as build123d's does (so it clears a
    /// curved face it starts on). For one right through a part, use <see cref="Operations.CutHole"/> with no depth.
    /// </summary>
    public Hole(double radius, double depth)
        : base(Failures.Building(() => "hole", () => Solid.MakeCylinder(radius, 2 * depth, new Plane(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1)))),
               Centered)
    {
        (Radius, HoleDepth) = (radius, 2 * depth);
    }

    /// <summary>The radius.</summary>
    public double Radius { get; }

    /// <summary>The depth of the cylinder cut: twice the depth given.</summary>
    public double HoleDepth { get; }
}

