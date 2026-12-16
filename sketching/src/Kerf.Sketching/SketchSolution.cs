using System.Collections.Immutable;
using Kerf.Modeling;
using Kerf.Topology;

namespace Kerf.Sketching;

/// <summary>
/// The codes of what a solve reports, the <c>sketching.*</c> family (sketching/docs/model.md lists them;
/// sketching/docs/diagnostics.md gives 17B's: <c>sketching.conflicting</c>, <c>sketching.redundant</c>, <c>sketching.flipped</c>).
/// </summary>
public static partial class SketchingDiagnostics
{
    /// <summary>
    /// The solve didn't reach positions where every constraint holds within <see cref="ConstrainedSketch.Tolerance"/>
    /// (an error): <c>sketching.not-converged</c>. The message names the constraints furthest from holding, and how far.
    /// </summary>
    public static DiagnosticCode NotConverged { get; } = new("sketching.not-converged");

    /// <summary>
    /// Every equation holds, but a constraint doesn't, the other way round or outside its ends (an error):
    /// <c>sketching.unsatisfied</c>. An angle met at 210° when 30° was asked, the middle of an arc found at the opposite
    /// point, a point that must be within a line's ends left beyond them.
    /// </summary>
    public static DiagnosticCode Unsatisfied { get; } = new("sketching.unsatisfied");

    /// <summary>
    /// The solved geometry has collapsed (an error): <c>sketching.degenerate</c>. A line of no length, a circle or arc of
    /// no radius, an arc whose ends meet, an ellipse of no major or minor radius; no edge can be made of it.
    /// </summary>
    public static DiagnosticCode Degenerate { get; } = new("sketching.degenerate");
}

/// <summary>A dimension's value, measured on the solved geometry: a distance or an angle, the other null.</summary>
/// <param name="Id">The dimension's id.</param>
/// <param name="Distance">A distance, length, radius or diameter in millimeters (never negative); null for an angle.</param>
/// <param name="Angle">An angle, in (-180°, 180°], or a sweep, in [0°, 360°), held in degrees as the solver measures it; null for a distance.</param>
public sealed record SketchMeasure(string Id, double? Distance, Kerf.Geometry.Angle? Angle)
{
    // The solver's number for a constraint: degrees for an angle's, millimeters otherwise
    internal static SketchMeasure Of(SketchConstraint constraint, double value)
        => constraint.IsAngular ? new(constraint.Id, null, Kerf.Geometry.Angle.FromDegrees(value)) : new(constraint.Id, value, null);
}

/// <summary>How far a constraint (or an arc's equal radii, under the arc's id) is from holding: its largest residual's magnitude, in millimetres.</summary>
/// <param name="Id">The constraint's id, or the arc's.</param>
/// <param name="Residual">The largest magnitude of its residuals (sketching/docs/equations.md).</param>
public sealed record SketchResidual(string Id, double Residual);

/// <summary>A solved curve as a Kerf edge, with the id of the entity it is.</summary>
/// <param name="Id">The entity's id.</param>
/// <param name="Edge">The edge, in the sketch's plane in space.</param>
public sealed record SketchEdge(string Id, Edge Edge)
{
    /// <summary>
    /// The curve's tags (<see cref="ConstrainedSketch.Tags"/>), in ordinal order; none if it has none. Only to read: the edge
    /// itself carries no tags, so edges given to <c>Operations.FindRegions</c> or <c>FillOutline</c> take none to the faces.
    /// For that, give them <see cref="SketchSolution.ToCurve(IEnumerable{string})"/> of the ids wanted (or
    /// <see cref="SketchSolution.ToCurve(bool)"/>), a <c>Curve</c> that carries them. Compared by value.
    /// </summary>
    public ImmutableArray<string> Tags { get; init; } = [];

    /// <summary>Whether the two are the same: the same id, the same edge (as <see cref="Kerf.Topology.Edge"/> compares) and the same tags.</summary>
    public bool Equals(SketchEdge? other) =>
        other is not null && Id == other.Id && Edge.Equals(other.Edge)
        && (Tags.IsDefault ? [] : Tags).SequenceEqual(other.Tags.IsDefault ? [] : other.Tags, StringComparer.Ordinal);

    /// <inheritdoc/>
    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Id);
        hash.Add(Edge);
        foreach (var tag in Tags.IsDefault ? [] : Tags)
            hash.Add(tag, StringComparer.Ordinal);
        return hash.ToHashCode();
    }
}

/// <summary>
/// A solved sketch: every entity where the solve put it, as numbers (<see cref="Entities"/>, <see cref="Position"/>) and
/// as Kerf geometry (<see cref="Edges()"/>, <see cref="GlobalPoint"/>), and each driven dimension's value. A failed solve
/// may carry one too (<see cref="Result{T}.TryGetInvalid"/>), holding the last positions reached, to look at. What the
/// solve reports is the result's <see cref="Result{T}.Diagnostics"/>, which the solution holds too, as
/// <see cref="Diagnostics"/>.
/// </summary>
public sealed partial class SketchSolution
{
    internal SketchSolution(ConstrainedSketch sketch, ImmutableArray<SketchMeasure> drivenValues, ImmutableArray<SketchResidual> residuals,
                            int iterations, ImmutableArray<Diagnostic> issues)
    {
        Sketch = sketch;
        DrivenValues = drivenValues;
        Residuals = residuals;
        Iterations = iterations;
        this.Diagnostics = issues;
        double max = 0;
        foreach (var r in residuals)
        {
            if (r.Residual > max)
                max = r.Residual;
        }

        MaximumResidual = max;
    }

    /// <summary>
    /// The sketch with its entities where the solve put them: its constraints are the same, and solving it again starts
    /// from this solution.
    /// </summary>
    public ConstrainedSketch Sketch { get; }

    /// <summary>The sketch's plane.</summary>
    public Frame3D Frame => Sketch.Frame;

    /// <summary>Every entity, solved, in the order they were added.</summary>
    public ImmutableArray<SketchEntity> Entities => Sketch.Entities;

    /// <summary>Each driven dimension's value, in the order the dimensions were added.</summary>
    public ImmutableArray<SketchMeasure> DrivenValues { get; }

    /// <summary>
    /// How far each constraint with equations (and each arc's equal radii) is from holding, in the order of their ids
    /// (ordinal), the order the solver keeps.
    /// </summary>
    public ImmutableArray<SketchResidual> Residuals { get; }

    /// <summary>The largest of <see cref="Residuals"/>, in millimetres: no more than <see cref="ConstrainedSketch.Tolerance"/> in a success.</summary>
    public double MaximumResidual { get; }

    /// <summary>How many steps the solve took, accepted or not, in all its phases (sketching/docs/solver.md, dragging.md).</summary>
    public int Iterations { get; }

    /// <summary>
    /// What the solve reports: the result's <see cref="Result{T}.Diagnostics"/>, the same diagnostics in the same order (the
    /// warnings, then the error of a failure), held with the solution so that it can be read without the result. Each names
    /// the constraints and entities it concerns in <see cref="Diagnostic.Ids"/>, the most concerned first, and carries the
    /// numbers a program needs in <see cref="Diagnostic.Values"/> (<see cref="SketchValues"/>; sketching/docs/diagnostics.md).
    /// </summary>
    public ImmutableArray<Diagnostic> Diagnostics { get; }

    /// <summary>An entity, solved.</summary>
    /// <exception cref="ArgumentException">No entity has the id <paramref name="id"/>.</exception>
    public SketchEntity Entity(string id) => Sketch.Entity(id);

    /// <summary>
    /// A point's solved position: a point entity's id, an entity's point (<c>"bottom.start"</c>), or a derived point's id
    /// (<see cref="ConstrainedSketch.PointAlong"/>; <see cref="DerivedPosition"/> asks without throwing).
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="point"/> names no point.</exception>
    /// <exception cref="InvalidOperationException"><paramref name="point"/> is a derived point that wasn't found (an end of
    /// its <c>PointBetween</c> off its curve once solved); the message says why, as the solve's
    /// <see cref="SketchingDiagnostics.DerivedPointFailed"/> warning did.</exception>
    public Point2D Position(string point) =>
        DerivedGlobal(point) is { } derived ? Local(Frame, derived) : Sketch.Position(point);

    /// <summary>A point's solved position in space, on the sketch's plane; for a derived point as <see cref="Position"/>.</summary>
    /// <exception cref="ArgumentException"><paramref name="point"/> names no point.</exception>
    /// <exception cref="InvalidOperationException"><paramref name="point"/> is a derived point that wasn't found; the
    /// message says why.</exception>
    public Point3D GlobalPoint(string point) => DerivedGlobal(point) ?? Global(Frame, Sketch.Position(point));

    /// <summary>
    /// A dimension's value measured on the solved geometry, driving or driven: a distance, length, radius or diameter in
    /// millimetres (never negative, <see cref="SketchMeasure.Distance"/>), an angle in (-180°, 180°] or a sweep in [0°, 360°)
    /// (<see cref="SketchMeasure.Angle"/>).
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="dimension"/> isn't a dimension of the sketch.</exception>
    public SketchMeasure Measure(string dimension)
    {
        var constraint = Sketch.Constraint(dimension);
        if (!constraint.IsDimension)
            throw new LayerArgumentException($"'{dimension}' is a {constraint.Kind} constraint, not a dimension.", nameof(dimension));
        return SketchMeasure.Of(constraint, Solving.Measures.Of(constraint, Sketch));
    }

    /// <summary>
    /// The solved lines, circles, arcs, ellipses, elliptical arcs and splines as Kerf edges in the sketch's plane, in the
    /// order they were added, each with its entity's id: what <c>Operations.FillOutline</c> and <c>Operations.FindRegions</c>
    /// take. The edges are made on each call, through the kernel (whose arithmetic may differ in the last bits between
    /// platforms, unlike the solved numbers). A circle is a whole circle; an arc runs counter-clockwise from its start to its
    /// end, which are its solved points exactly. An ellipse is <c>Edge.MakeEllipse</c>'s, centred on its centre with its x
    /// axis along the major axis; an elliptical arc is the same ellipse's, counter-clockwise from the ellipse's point at its
    /// start's parameter to its end's, which are its solved points within the solve's residual. A spline is the kernel's
    /// B-spline of its solved control points, knots and degree. In a failure's solution, entities that have collapsed are
    /// left out. Reference geometry (<see cref="SketchEntity.IsReference"/>) isn't the profile and is left out:
    /// <see cref="Edges(bool)"/> includes it.
    /// </summary>
    public ImmutableArray<SketchEdge> Edges() => Edges(includeReferences: false);

    /// <summary>
    /// The solved curves as Kerf edges, as <see cref="Edges()"/> makes them, with reference geometry too
    /// when <paramref name="includeReferences"/> is true.
    /// </summary>
    public ImmutableArray<SketchEdge> Edges(bool includeReferences)
    {
        var edges = ImmutableArray.CreateBuilder<SketchEdge>();
        foreach (var entity in Entities)
        {
            if (entity is not SketchPoint && (includeReferences || !entity.IsReference) && !Solving.SketchSolver.IsDegenerate(entity, out _))
                edges.Add(new SketchEdge(entity.Id, MakeEdge(entity)) { Tags = Sketch.TagsOf(entity.Id) });
        }

        return edges.ToImmutable();
    }

    /// <summary>One solved line, circle, arc, ellipse, elliptical arc or spline as a Kerf edge, as <see cref="Edges()"/> makes it.</summary>
    /// <exception cref="ArgumentException"><paramref name="curve"/> isn't a curve of the sketch.</exception>
    /// <exception cref="InvalidOperationException">The curve has collapsed (in a failure's solution).</exception>
    public Edge Edge(string curve)
    {
        var entity = Sketch.Entity(curve);
        if (entity is SketchPoint)
            throw new LayerArgumentException($"'{curve}' is a point; a point has no edge (see GlobalPoint).", nameof(curve));
        if (Solving.SketchSolver.IsDegenerate(entity, out string why))
            throw new InvalidOperationException($"'{curve}' has collapsed ({why}), so no edge can be made of it.");
        return MakeEdge(entity);
    }

    private Edge MakeEdge(SketchEntity entity) => MakeEdge(Frame, entity);

    private static Edge MakeEdge(Frame3D frame, SketchEntity entity)
    {
        switch (entity)
        {
            case SketchLine line:
                return global::Kerf.Construction.ShapeFactory.Line(Global(frame, line.Start), Global(frame, line.End)).Value;
            case SketchCircle circle:
                return global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(frame.WithOrigin(Global(frame, circle.Center)), circle.Radius)).Value;
            case SketchEllipse ellipse:
                return MakeEllipse(frame, ellipse, null);
            case SketchEllipseArc ellipseArc:
                return MakeEllipse(frame, ellipseArc, ellipseArc);
            case SketchSpline spline:
                // The kernel's B-spline of the same control points, knots and degree: the same curve (unit 19D2)
                return new BSpline(spline.ControlPoints.Select(p => Global(frame, p)), spline.Knots, spline.Degree).Edge;
            default:
            {
                // Through the middle of the counter-clockwise arc: the centre plus the radius along the chord's clockwise
                // normal, which points into the arc whatever its sweep
                var arc = (SketchArc)entity;
                double qx = arc.End.X - arc.Start.X, qy = arc.End.Y - arc.Start.Y;
                double chord = Math.Sqrt(qx * qx + qy * qy), r = arc.Radius;
                var middle = new Point2D(arc.Center.X + r * qy / chord, arc.Center.Y - r * qx / chord);
                return new ThreePointArc(Global(frame, arc.Start), Global(frame, middle), Global(frame, arc.End)).Edge;
            }
        }
    }

    // Kerf.Modeling's degrees to radians (its Constants.DegToRad), as the factory multiplied by it
    private const double DegToRad = Math.PI / 180.0;

    // The ellipse in the plane at the center with its x axis along the major axis, turned a quarter turn where the minor
    // radius is the larger (Ellipse3D.FromRadii); an arc from its start's parameter to its
    // end's, counter-clockwise, the parameter of P being the angle of (X/a, Y/b), X and Y its coordinates along the axes.
    // Before D3 this was Kerf.Modeling's Edge.MakeEllipse, which D3 deleted (decision 3039): the same steps, in the
    // kernel's public calls, so the same edge to the bit.
    private static Edge MakeEllipse(Frame3D frame, IEllipse ellipse, SketchEllipseArc? arc)
    {
        double mx = ellipse.MajorAxisEnd.X - ellipse.Center.X, my = ellipse.MajorAxisEnd.Y - ellipse.Center.Y;
        double a = Math.Sqrt(mx * mx + my * my), b = ellipse.MinorRadius;
        var xDir = frame.XDirection * (mx / a) + frame.YDirection * (my / a);
        var plane = Frame3D.At(Global(frame, ellipse.Center), xDir, frame.ZDirection);
        double correction = b > a ? 90.0 * DegToRad : 0.0;
        var curve = Ellipse3D.FromRadii(plane, a, b);   // turned a quarter where b is the larger: angles on it less the correction
        // A full ellipse, as the factory made one where the arc's ends are at one parameter
        if (arc is null || Parameter(arc.Start) == Parameter(arc.End))
            return global::Kerf.Construction.ShapeFactory.FromCurve(new EllipseCurve3D(curve)).Value;
        double start = Parameter(arc.Start) * DegToRad - correction, end = Parameter(arc.End) * DegToRad - correction;
        if (end <= start)
            end += 2 * Math.PI;
        return global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(curve, Angle.FromRadians(start), Angle.FromRadians(end), true).Value).Value;

        double Parameter(Point2D p)
        {
            double dx = p.X - ellipse.Center.X, dy = p.Y - ellipse.Center.Y;
            double x = (dx * mx + dy * my) / a, y = (mx * dy - my * dx) / a;
            return Math.Atan2(y / b, x / a) * (180 / Math.PI);
        }
    }

    private static Point3D Global(Frame3D plane, Point2D p) => plane.FromLocalCoordinates(new Point3D(p.X, p.Y, 0));

    private static Point2D Local(Frame3D plane, Point3D p)
    {
        var local = plane.ToLocalCoordinates(p);
        return new Point2D(local.X, local.Y);
    }
}
