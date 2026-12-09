using System.Collections;

namespace Kerf.Modeling;

/// <summary>
/// A set of placements to put objects at: <c>new GridPlacements(10, 10, 2, 2) * new Circle(1)</c> places four circles.
/// </summary>
public class PlacementList : IReadOnlyList<Placement>
{
    /// <summary>A placement list of the given placements.</summary>
    public PlacementList(IEnumerable<Placement> placements) => LocalPlacements = [.. placements];

    /// <summary>Placements at each of the given objects: points, vertices, placements, frames, axes or (planar) faces, or
    /// collections of them (build123d's <c>Placements</c>).</summary>
    /// <exception cref="ArgumentException">An object of another type.</exception>
    public PlacementList(params IEnumerable<object> points) : this(MoveToExisting(points.SelectMany(Flatten).Select(ToPlacement)))
    {
    }

    /// <summary>
    /// The most placements a pattern can have (decision 1856): 100 bytes or so each, so a billion would take more memory than
    /// most machines have before anything had been placed, and no model could use them.
    /// </summary>
    public const int MaxCount = 10_000_000;

    /// <exception cref="ArgumentException">Too many.</exception>
    private protected static void CheckCount(long count)
    {
        if (count > MaxCount)
            throw new ArgumentException($"A pattern of {count} placements is more than the {MaxCount} allowed");
    }

    /// <summary>The placements, in local construction coordinates.</summary>
    public IReadOnlyList<Placement> LocalPlacements { get; }

    /// <summary>The placements (the same as <see cref="LocalPlacements"/>).</summary>
    public IReadOnlyList<Placement> Placements => LocalPlacements;

    /// <inheritdoc/>
    public int Count => LocalPlacements.Count;

    /// <inheritdoc/>
    public Placement this[int index] => LocalPlacements[index];

    /// <inheritdoc/>
    public IEnumerator<Placement> GetEnumerator() => LocalPlacements.GetEnumerator();

    IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();

    /// <summary>
    /// The placements moved as a group to each of the enclosing context's placements. Without an enclosing context (algebra
    /// mode) they are returned as they are.
    /// </summary>
    internal static IEnumerable<Placement> MoveToExisting(IEnumerable<Placement> local) => local;

    private static IEnumerable<object> Flatten(object o) =>
        o is IEnumerable e and not IShape ? e.Cast<object>().SelectMany(Flatten) : [o];

    private static Placement ToPlacement(object point) => (point is IShape held ? TopoUtil.Typed(held.AsShape()) : point) switch
    {
        Placement l => l,
        Point3D q => Placement.At(q),
        Vector3D v => Placement.Translation(v),
        Vertex v => Placement.At(v.Point),
        ValueTuple<double, double> t => Placement.At(new Point3D(t.Item1, t.Item2, 0)),
        ValueTuple<double, double, double> t => Placement.At(new Point3D(t.Item1, t.Item2, t.Item3)),
        ValueTuple<int, int> t => Placement.At(new Point3D(t.Item1, t.Item2, 0)),
        ValueTuple<int, int, int> t => Placement.At(new Point3D(t.Item1, t.Item2, t.Item3)),
        Frame3D p => Placement.FromFrame(p),
        Axis3D a => Placement.FromFrame(Frame3D.At(a.Origin, zDirection: a.Direction)),
        Face f => Placement.FromFrame(Frame3D.Of(f)),
        _ => throw new ArgumentException($"A placement list doesn't accept type {point.GetType().Name}"),
    };
}

/// <summary>A rectangular grid of placements, aligned (by default centered) about the origin.</summary>
public class GridPlacements : PlacementList
{
    /// <summary>A grid of <paramref name="xCount"/> × <paramref name="yCount"/> placements.</summary>
    /// <exception cref="ArgumentException">A count is less than one.</exception>
    public GridPlacements(double xSpacing, double ySpacing, int xCount, int yCount, Alignment? align = null)
        : base(MoveToExisting(Make(xSpacing, ySpacing, xCount, yCount, Expand(align), out var size, out var min)))
    {
        (XSpacing, YSpacing, XCount, YCount, Align) = (xSpacing, ySpacing, xCount, yCount, Expand(align));
        (Size, Minimum) = (size, min);
        Maximum = Minimum + Size;
    }

    /// <summary>The horizontal spacing.</summary>
    public double XSpacing { get; }

    /// <summary>The vertical spacing.</summary>
    public double YSpacing { get; }

    /// <summary>The number of placements along X.</summary>
    public int XCount { get; }

    /// <summary>The number of placements along Y.</summary>
    public int YCount { get; }

    /// <summary>The alignment of the grid.</summary>
    public Alignment Align { get; }

    /// <summary>The size of the grid.</summary>
    public Vector3D Size { get; }

    /// <summary>The grid's bottom left corner.</summary>
    public Point3D Minimum { get; }

    /// <summary>The grid's top right corner.</summary>
    public Point3D Maximum { get; }

    internal static Alignment Expand(Alignment? align) =>
        align is { } a ? (a.Count == 1 ? new Alignment(a[0]!.Value, a[0]!.Value) : a) : new Alignment(Kerf.Modeling.Align.Center, Kerf.Modeling.Align.Center);

    private static List<Placement> Make(double xSpacing, double ySpacing, int xCount, int yCount, Alignment align, out Vector3D size, out Point3D min)
    {
        if (xCount < 1 || yCount < 1)
            throw new ArgumentException($"At least 1 elements required, requested {xCount}, {yCount}");
        CheckCount((long)xCount * yCount);
        size = new Vector3D(xSpacing * (xCount - 1), ySpacing * (yCount - 1), 0);
        var offset = align.Offset(Point3D.Origin, size.ToPoint());
        min = offset.ToPoint();
        var placements = new List<Placement>();
        for (int i = 0; i < xCount; i++)
            for (int j = 0; j < yCount; j++)
                placements.Add(Placement.Translation(offset + new Vector3D(i * xSpacing, j * ySpacing, 0)));
        return placements;
    }
}

/// <summary>Placements evenly round a circle, by default turned to follow it.</summary>
public class PolarPlacements : PlacementList
{
    /// <summary>
    /// <paramref name="count"/> placements on a circle of <paramref name="radius"/>, from <paramref name="startAngle"/> over
    /// <paramref name="sweepAngle"/> (including the end with <paramref name="endpoint"/>), each turned to the
    /// circle's tangent unless <paramref name="rotate"/> is false.
    /// </summary>
    /// <exception cref="ArgumentException">The count is less than one.</exception>
    /// <remarks>Left null, <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    public PolarPlacements(double radius, int count, Angle startAngle = default, Angle? sweepAngle = null, bool rotate = true,
                          bool endpoint = false)
        : base(MoveToExisting(Make(radius, count, startAngle.Degrees, (sweepAngle?.Degrees ?? 360.0), rotate, endpoint)))
    {
    }

    private static List<Placement> Make(double radius, int count, double startAngle, double angularRange, bool rotate, bool endpoint)
    {
        if (count < 1)
            throw new ArgumentException($"At least 1 elements required, requested {count}");
        CheckCount(count);
        var step = count == 1 ? 0.0 : angularRange / (count - (endpoint ? 1 : 0));
        var placements = new List<Placement>();
        for (int i = 0; i < count; i++)
            placements.Add(Placement.TurnedAt(new Vector3D(radius, 0, 0).Rotated(Axis3D.ZAxis, Angle.FromDegrees(startAngle + step * i)).ToPoint(),
                                             new Direction3D(0, 0, 1), Angle.FromDegrees(rotate ? step * i + startAngle : 0)));
        return placements;
    }
}

/// <summary>A hexagonal array of placements (as for a honeycomb of circles), aligned (by default centered) about the origin.</summary>
public class HexPlacements : PlacementList
{
    /// <summary>
    /// A hex array of <paramref name="xCount"/> × <paramref name="yCount"/> placements. <paramref name="radius"/> is the
    /// apothem (the inscribed radius), or with <paramref name="radiusToCorners"/> the radius to the hexagons' vertices; for an
    /// array of circles use the circle's radius plus half the spacing.
    /// </summary>
    /// <exception cref="ArgumentException">A spacing or count isn't positive.</exception>
    public HexPlacements(double radius, int xCount, int yCount, bool radiusToCorners = false, Alignment? align = null)
        : base(MoveToExisting(Make(radius, xCount, yCount, radiusToCorners, GridPlacements.Expand(align), out var diagonal, out var apothem)))
    {
        (Radius, XCount, YCount, IsRadiusToCorners, Align, Diagonal, Apothem) =
            (radius, xCount, yCount, radiusToCorners, GridPlacements.Expand(align), diagonal, apothem);
    }

    /// <summary>The radius as given.</summary>
    public double Radius { get; }

    /// <summary>The radius of the inscribed circle (the minor radius).</summary>
    public double Apothem { get; }

    /// <summary>The major diameter: twice the major radius.</summary>
    public double Diagonal { get; }

    /// <summary>The number of columns.</summary>
    public int XCount { get; }

    /// <summary>The number of rows.</summary>
    public int YCount { get; }

    /// <summary>Whether <see cref="Radius"/> is the major radius.</summary>
    public bool IsRadiusToCorners { get; }

    /// <summary>The alignment of the array.</summary>
    public Alignment Align { get; }

    private static List<Placement> Make(double radius, int xCount, int yCount, bool majorRadius, Alignment align,
                                       out double diagonal, out double apothem)
    {
        if (majorRadius)
            (diagonal, apothem) = (2 * radius, radius * Math.Cos(Math.PI / 6));
        else
            (diagonal, apothem) = (4 * radius / Math.Sqrt(3), radius);
        var xSpacing = 3 * diagonal / 4;
        var ySpacing = diagonal * Math.Sqrt(3) / 2;
        if (xSpacing <= 0 || ySpacing <= 0 || xCount < 1 || yCount < 1)
            throw new ArgumentException("Spacing and count must be > 0 ");
        CheckCount((long)xCount * yCount);
        // The raw coordinates from the bottom left
        var points = new List<Point3D>();
        for (int x = 0; x < xCount; x += 2)
            for (int y = 0; y < yCount; y++)
                points.Add(new Point3D(xSpacing * x, ySpacing * y + ySpacing / 2, 0));
        for (int x = 1; x < xCount; x += 2)
            for (int y = 0; y < yCount; y++)
                points.Add(new Point3D(xSpacing * x, ySpacing * y + ySpacing, 0));
        // The minimum point and size of the array, as sorting by axis finds them
        var byX = points.OrderBy(p => p.X).ToList();
        var byY = points.OrderBy(p => p.Y).ToList();
        var size = new Point3D(byX[^1].X - byX[0].X, byY[^1].Y - byY[0].Y, 0);
        var minCorner = new Point3D(byX[0].X, byY[0].Y, 0);
        var offset = align.Offset(new Point3D(0, 0, 0), size);
        return [.. points.Select(p => Placement.Translation(p + offset - minCorner))];
    }
}
