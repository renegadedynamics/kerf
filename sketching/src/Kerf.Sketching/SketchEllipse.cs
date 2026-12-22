namespace Kerf.Sketching;

/// <summary>
/// An ellipse of centre <see cref="Center"/> (<c>id.center</c>), whose major axis runs from the centre to
/// <see cref="MajorAxisEnd"/> (<c>id.major</c>), and whose minor radius is <see cref="MinorRadius"/> (unit 19D1). Five freedoms:
/// the centre, the axis's end and the minor radius, a variable of its own as a circle's radius is.
/// </summary>
/// <remarks>
/// The solve doesn't keep the minor radius the smaller: an ellipse whose minor radius ends larger than its major is the
/// same ellipse with its axes' roles swapped, and its edge is made so; the solve warns of it (<c>sketching.flipped</c>)
/// when it was drawn the other way round.
/// </remarks>
public sealed record SketchEllipse : SketchEntity, IEllipse
{
    private static readonly string[] Names = ["center", "major"];

    internal SketchEllipse(string id, Point2D center, Point2D major, double minorRadius) : base(id)
    {
        Center = center;
        MajorAxisEnd = major;
        MinorRadius = minorRadius;
    }

    /// <summary>Its centre.</summary>
    public Point2D Center { get; }

    /// <summary>The end of its major axis.</summary>
    public Point2D MajorAxisEnd { get; }

    /// <summary>Its major radius, |major − centre|.</summary>
    public double MajorRadius => Distance(Center, MajorAxisEnd);

    /// <summary>Its minor radius, along the axis a quarter turn counter-clockwise from the major.</summary>
    public double MinorRadius { get; }

    internal override ReadOnlySpan<string> PointNames => Names;

    internal override int ScalarCount => 1;

    internal override double Scalar => MinorRadius;

    internal override Point2D PointAt(int index) => index == 0 ? Center : MajorAxisEnd;

    internal override SketchEntity With(ReadOnlySpan<double> c) => new SketchEllipse(Id, new(c[0], c[1]), new(c[2], c[3]), c[4]);
}

/// <summary>
/// An arc of the ellipse of centre <see cref="Center"/>, major axis's end <see cref="MajorAxisEnd"/> and minor radius
/// <see cref="MinorRadius"/>, from <see cref="Start"/> counter-clockwise to <see cref="End"/> (<c>id.center</c>,
/// <c>id.major</c>, <c>id.start</c>, <c>id.end</c>), seen from the plane's normal (unit 19D1). The solve keeps the start
/// and end on the ellipse, two equations of its own, so seven freedoms; drawn, they may be off it.
/// </summary>
public sealed record SketchEllipseArc : SketchEntity, IEllipse
{
    private static readonly string[] Names = ["center", "major", "start", "end"];

    internal SketchEllipseArc(string id, Point2D center, Point2D major, double minorRadius, Point2D start, Point2D end) : base(id)
    {
        Center = center;
        MajorAxisEnd = major;
        MinorRadius = minorRadius;
        Start = start;
        End = end;
    }

    /// <summary>Its ellipse's centre.</summary>
    public Point2D Center { get; }

    /// <summary>The end of its ellipse's major axis (which needn't be on the arc).</summary>
    public Point2D MajorAxisEnd { get; }

    /// <summary>Its ellipse's major radius, |major − centre|.</summary>
    public double MajorRadius => Distance(Center, MajorAxisEnd);

    /// <summary>Its ellipse's minor radius.</summary>
    public double MinorRadius { get; }

    /// <summary>Where it starts.</summary>
    public Point2D Start { get; }

    /// <summary>Where it ends, counter-clockwise from <see cref="Start"/>.</summary>
    public Point2D End { get; }

    internal override ReadOnlySpan<string> PointNames => Names;

    internal override int ScalarCount => 1;

    internal override double Scalar => MinorRadius;

    internal override Point2D PointAt(int index) => index switch { 0 => Center, 1 => MajorAxisEnd, 2 => Start, _ => End };

    internal override SketchEntity With(ReadOnlySpan<double> c) =>
        new SketchEllipseArc(Id, new(c[0], c[1]), new(c[2], c[3]), c[8], new(c[4], c[5]), new(c[6], c[7]));
}

/// <summary>An ellipse or an elliptical arc's ellipse.</summary>
internal interface IEllipse
{
    Point2D Center { get; }

    Point2D MajorAxisEnd { get; }

    double MinorRadius { get; }
}

/// <summary>
/// The ellipse's geometry on plain numbers, for the checks, flips and diagnostics (the solve's own is
/// <c>Equations.Ellipse.cs</c>, with derivatives). In the ellipse's frame a point P is (s, t) = (dot(P − C, m),
/// cross(m, P − C)), m = M − C, and in the frame stretched along the minor axis by a/b, where the ellipse is the circle of
/// radius a, (s/a, t/b).
/// </summary>
internal static class EllipseGeometry
{
    /// <summary>
    /// The outward normal at <paramref name="p"/>, (s/a²)·m + (t/b²)·m⊥, scaled so that it is P − C on a circle; zero if
    /// the ellipse has no axis or no minor radius.
    /// </summary>
    public static (double X, double Y) Normal(IEllipse e, Point2D p)
    {
        double mx = e.MajorAxisEnd.X - e.Center.X, my = e.MajorAxisEnd.Y - e.Center.Y;
        double a2 = mx * mx + my * my, b2 = e.MinorRadius * e.MinorRadius;
        if (a2 == 0 || b2 == 0)
            return (0, 0);
        double dx = p.X - e.Center.X, dy = p.Y - e.Center.Y;
        double s = dx * mx + dy * my, t = mx * dy - my * dx;
        double u = s / a2, v = t / b2;
        return (u * mx - v * my, u * my + v * mx);
    }

    /// <summary>Where the line through <paramref name="a"/> and <paramref name="b"/> comes nearest the ellipse's centre in its stretched frame: where it touches, if tangent; null if there is no line or no ellipse.</summary>
    public static Point2D? LineTouch(IEllipse e, Point2D a, Point2D b)
    {
        double mx = e.MajorAxisEnd.X - e.Center.X, my = e.MajorAxisEnd.Y - e.Center.Y;
        double major = Math.Sqrt(mx * mx + my * my), minor = e.MinorRadius;
        if (major == 0 || minor == 0)
            return null;
        var (ax, ay) = Stretched(e, a, major, minor);
        var (bx, by) = Stretched(e, b, major, minor);
        double dx = bx - ax, dy = by - ay;
        double d2 = dx * dx + dy * dy;
        if (d2 == 0)
            return null;
        double k = -(ax * dx + ay * dy) / d2;
        double fx = ax + k * dx, fy = ay + k * dy;   // the foot, stretched: (X, Y·a/b)
        double along = fx / major, across = fy * minor / major / major;   // X/a and Y/a
        return new Point2D(e.Center.X + along * mx - across * my, e.Center.Y + along * my + across * mx);
    }

    private static (double X, double Y) Stretched(IEllipse e, Point2D p, double major, double minor)
    {
        double mx = e.MajorAxisEnd.X - e.Center.X, my = e.MajorAxisEnd.Y - e.Center.Y;
        double dx = p.X - e.Center.X, dy = p.Y - e.Center.Y;
        return ((dx * mx + dy * my) / major, (mx * dy - my * dx) / minor);
    }
}
