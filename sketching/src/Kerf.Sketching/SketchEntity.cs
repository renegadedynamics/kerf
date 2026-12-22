using Kerf.Sketching.Numerics;

namespace Kerf.Sketching;

/// <summary>
/// An entity of a <see cref="ConstrainedSketch"/>: a <see cref="SketchPoint"/>, <see cref="SketchLine"/>,
/// <see cref="SketchCircle"/>, <see cref="SketchArc"/>, <see cref="SketchEllipse"/>, <see cref="SketchEllipseArc"/> or
/// <see cref="SketchSpline"/>, in the sketch plane's 2D coordinates (millimetres), with an id the caller chose. In a sketch
/// its coordinates are where it is drawn, the solve's starting point; in a <see cref="SketchSolution"/> they are where the
/// solve put it.
/// </summary>
/// <remarks>
/// An entity's points are addressed as <c>id.start</c>, <c>id.end</c>, <c>id.center</c> and <c>id.major</c>, as each
/// kind has them; a point entity is addressed by its id alone (sketching/docs/model.md).
/// </remarks>
public abstract record SketchEntity
{
    private protected SketchEntity(string id) => Id = id;

    /// <summary>The id the caller gave it: unique in its sketch among entities and constraints, with no '.'.</summary>
    public string Id { get; }

    /// <summary>
    /// Whether it is reference geometry, projected from a solid (<see cref="ConstrainedSketch.Project(string, Kerf.Topology.Edge)"/>):
    /// fixed where it was projected, never moved by the solve, and not part of the profile (<see cref="SketchSolution.Edges()"/>
    /// leaves it out unless asked). Constraints refer to it as to any other entity.
    /// </summary>
    public bool IsReference { get; private init; }

    // How a reference's projection degenerated (an edge seen end-on, a circle edge-on), said as a warning by each solve; null if it didn't
    internal string? Degenerated { get; private init; }

    // This entity as reference geometry, with what its projection degenerated to
    internal SketchEntity AsReference(string? degenerated) => this with { IsReference = true, Degenerated = degenerated };

    // Its points' names (as written after "id.") and positions, in a fixed order; a point entity's one point has no name
    internal abstract ReadOnlySpan<string> PointNames { get; }

    internal abstract Point2D PointAt(int index);

    // Its variables after its points' coordinates: a circle's radius, an ellipse's minor radius (0 or 1 of them)
    internal virtual int ScalarCount => 0;

    internal virtual double Scalar => 0;

    // How many variables it has: its points' coordinates, then its scalar
    internal int CoordinateCount => 2 * PointNames.Length + ScalarCount;

    // The same entity with its points at these positions (and, for a circle or ellipse, this radius), in PointNames' order
    internal abstract SketchEntity With(ReadOnlySpan<double> coordinates);

    // The direction a line, or an ellipse's major axis, gives Horizontal, Vertical, Parallel, Perpendicular, Collinear
    // and Angle, and Symmetric's mirror: a line's start and end, an ellipse's centre and major axis's end
    internal static (Point2D Start, Point2D End) Axis(SketchEntity entity) => entity switch
    {
        SketchLine line => (line.Start, line.End),
        IEllipse ellipse => (ellipse.Center, ellipse.MajorAxisEnd),
        _ => throw new InvalidOperationException("Only a line or an ellipse has an axis."),
    };

    internal static double Distance(Point2D a, Point2D b)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y;
        return Math.Sqrt(dx * dx + dy * dy);
    }
}

/// <summary>A point, addressed by its id.</summary>
public sealed record SketchPoint : SketchEntity
{
    private static readonly string[] Names = [""];

    internal SketchPoint(string id, Point2D position) : base(id) => Position = position;

    /// <summary>Its position.</summary>
    public Point2D Position { get; }

    internal override ReadOnlySpan<string> PointNames => Names;

    internal override Point2D PointAt(int index) => Position;

    internal override SketchEntity With(ReadOnlySpan<double> c) => new SketchPoint(Id, new(c[0], c[1]));
}

/// <summary>A line segment from <see cref="Start"/> to <see cref="End"/> (<c>id.start</c>, <c>id.end</c>).</summary>
public sealed record SketchLine : SketchEntity
{
    private static readonly string[] Names = ["start", "end"];

    internal SketchLine(string id, Point2D start, Point2D end) : base(id)
    {
        Start = start;
        End = end;
    }

    /// <summary>Where it starts.</summary>
    public Point2D Start { get; }

    /// <summary>Where it ends.</summary>
    public Point2D End { get; }

    /// <summary>Its length, |end − start|.</summary>
    public double Length => Distance(Start, End);

    internal override ReadOnlySpan<string> PointNames => Names;

    internal override Point2D PointAt(int index) => index == 0 ? Start : End;

    internal override SketchEntity With(ReadOnlySpan<double> c) => new SketchLine(Id, new(c[0], c[1]), new(c[2], c[3]));
}

/// <summary>A circle of centre <see cref="Center"/> (<c>id.center</c>) and radius <see cref="Radius"/>.</summary>
public sealed record SketchCircle : SketchEntity
{
    private static readonly string[] Names = ["center"];

    internal SketchCircle(string id, Point2D center, double radius) : base(id)
    {
        Center = center;
        Radius = radius;
    }

    /// <summary>Its centre.</summary>
    public Point2D Center { get; }

    /// <summary>Its radius.</summary>
    public double Radius { get; }

    internal override ReadOnlySpan<string> PointNames => Names;

    internal override int ScalarCount => 1;

    internal override double Scalar => Radius;

    internal override Point2D PointAt(int index) => Center;

    internal override SketchEntity With(ReadOnlySpan<double> c) => new SketchCircle(Id, new(c[0], c[1]), c[2]);
}

/// <summary>
/// An arc of centre <see cref="Center"/>, from <see cref="Start"/> counter-clockwise to <see cref="End"/>
/// (<c>id.center</c>, <c>id.start</c>, <c>id.end</c>), seen from the plane's normal (decision 2481). The solve keeps
/// |start − centre| = |end − centre|; drawn, the two may differ.
/// </summary>
public sealed record SketchArc : SketchEntity
{
    private static readonly string[] Names = ["center", "start", "end"];

    internal SketchArc(string id, Point2D center, Point2D start, Point2D end) : base(id)
    {
        Center = center;
        Start = start;
        End = end;
    }

    /// <summary>Its centre.</summary>
    public Point2D Center { get; }

    /// <summary>Where it starts.</summary>
    public Point2D Start { get; }

    /// <summary>Where it ends, counter-clockwise from <see cref="Start"/>.</summary>
    public Point2D End { get; }

    /// <summary>Its radius, measured at its start: |start − centre|.</summary>
    public double Radius => Distance(Center, Start);

    /// <summary>
    /// Its sweep, counter-clockwise from start to end, in [0°, 360°): the angle from start − centre to end − centre, by
    /// Kerf's own atan2 (decision 2482), so the same bit for bit everywhere; held in degrees.
    /// </summary>
    public Kerf.Geometry.Angle SweepAngle => Kerf.Geometry.Angle.FromDegrees(Sweep(Center, Start, End));

    internal override ReadOnlySpan<string> PointNames => Names;

    internal override Point2D PointAt(int index) => index switch { 0 => Center, 1 => Start, _ => End };

    internal override SketchEntity With(ReadOnlySpan<double> c) => new SketchArc(Id, new(c[0], c[1]), new(c[2], c[3]), new(c[4], c[5]));

    internal static double Sweep(Point2D center, Point2D start, Point2D end)
    {
        double ux = start.X - center.X, uy = start.Y - center.Y, vx = end.X - center.X, vy = end.Y - center.Y;
        double angle = KerfAngles.Atan2Degrees(ux * vy - uy * vx, ux * vx + uy * vy);
        return angle < 0 ? angle + 360.0 : angle;
    }
}
