using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using Kerf.Modeling;

namespace Kerf.Sketching;

/// <summary>
/// A sketch in a plane: points, lines, circles, arcs, ellipses, elliptical arcs and splines, drawn roughly, and the
/// constraints and dimensions they must meet, each with an id the caller chooses. <see cref="Solve()"/> moves the entities
/// from where they are drawn to the nearest positions that meet every constraint.
/// </summary>
/// <remarks>
/// <para>
/// A sketch is a value (decision 2039): each method returns a new sketch and leaves this one as it was, so a sketch can be
/// kept, shared between threads and built on. Entities come before the constraints that name them.
/// </para>
/// <para>
/// Ids are unique among a sketch's entities and constraints together, non-empty, and have no '.': an entity's points are
/// addressed as <c>id.start</c>, <c>id.end</c>, <c>id.center</c> and <c>id.major</c> (a line has a start and an end; a
/// circle a centre; an arc a centre, a start and an end; an ellipse a centre and its major axis's end; an elliptical arc
/// those, a start and an end; a spline its control points, <c>id.start</c>, <c>id.p1</c>, …, <c>id.end</c>), and a point
/// entity by its id. Coordinates are the plane's, in millimetres; angles are in degrees, counter-clockwise seen from the
/// plane's normal.
/// </para>
/// <para>
/// Misuse throws an <see cref="ArgumentException"/>: a null, an id that is empty, has a '.' or is taken, a reference to no
/// entity or point, an entity of the wrong kind, a value that isn't finite, a negative length, distance or radius. What a
/// maker's sketch can do (constraints that conflict, that can't all hold, geometry that collapses) is reported by the
/// <see cref="Result{T}"/> of <see cref="Solve()"/>, never thrown.
/// </para>
/// </remarks>
/// <example>
/// A 40 × 20 rectangle, fully constrained:
/// <code>
/// var sketch = new ConstrainedSketch(Frame3D.XY)
///     .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
///     .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
///     .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
///     .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
///     .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
///     .Length("width", "bottom", 40).Length("height", "left", 20).Fix("origin", "bottom.start");
/// Result&lt;SketchSolution&gt; solved = sketch.Solve();
/// Sketch face = Operations.FillOutline(solved.Value.Edges().Select(e => e.Edge));   // 800 mm²
/// </code>
/// </example>
public sealed partial class ConstrainedSketch
{
    /// <summary>
    /// The solve's tolerance, in millimetres: a constraint holds when each of its residuals (sketching/docs/equations.md,
    /// all lengths) is no more than this. It is Kerf's confusion tolerance (two points closer than this are the same
    /// point), and it is the one tolerance for whether a sketch is satisfied, and (from 17B) for which constraints are
    /// redundant or conflict.
    /// </summary>
    public const double Tolerance = 1e-7;

    private readonly ImmutableDictionary<string, SketchEntity> _entityById;
    private readonly ImmutableDictionary<string, SketchConstraint> _constraintById;
    private readonly Solving.SolveStructure _structure;   // what solves of this structure share (unit 17C)
    private readonly ImmutableSortedDictionary<string, ImmutableArray<string>> _tags;   // each tagged point or curve's tags (decision 83006)
    private readonly ImmutableArray<SketchDerivedPoint> _derived;   // points found after solving (decision 84007)

    /// <summary>An empty sketch in <paramref name="frame"/> (<see cref="Frame3D.XY"/> if null).</summary>
    public ConstrainedSketch(Frame3D? frame = null)
        : this(frame ?? Frame3D.XY, [], [], ImmutableDictionary.Create<string, SketchEntity>(StringComparer.Ordinal),
               ImmutableDictionary.Create<string, SketchConstraint>(StringComparer.Ordinal))
    {
    }

    private ConstrainedSketch(Frame3D frame, ImmutableArray<SketchEntity> entities, ImmutableArray<SketchConstraint> constraints,
                              ImmutableDictionary<string, SketchEntity> entityById, ImmutableDictionary<string, SketchConstraint> constraintById,
                              Solving.SolveStructure? structure = null, ImmutableSortedDictionary<string, ImmutableArray<string>>? tags = null,
                              ImmutableArray<SketchDerivedPoint> derived = default)
    {
        Frame = frame;
        _tags = tags ?? NoTags;
        _derived = derived.IsDefault ? [] : derived;
        Entities = entities;
        Constraints = constraints;
        _entityById = entityById;
        _constraintById = constraintById;
        _structure = structure ?? new();
    }

    /// <summary>The plane the sketch is in; its coordinates are this plane's local x and y.</summary>
    public Frame3D Frame { get; }

    /// <summary>The entities, in the order they were added.</summary>
    public ImmutableArray<SketchEntity> Entities { get; }

    /// <summary>The constraints and dimensions, in the order they were added.</summary>
    public ImmutableArray<SketchConstraint> Constraints { get; }

    // ---- Reading ----

    /// <summary>Whether an entity or constraint has the id <paramref name="id"/>.</summary>
    public bool Contains(string id)
    {
        LayerArgumentNullException.ThrowIfNull(id);
        return _entityById.ContainsKey(id) || _constraintById.ContainsKey(id) || IsDerived(id);
    }

    /// <summary>The entity with the id <paramref name="id"/>.</summary>
    /// <exception cref="ArgumentException">No entity has that id.</exception>
    public SketchEntity Entity(string id)
    {
        LayerArgumentNullException.ThrowIfNull(id);
        return _entityById.TryGetValue(id, out var entity) ? entity : throw new LayerArgumentException($"The sketch has no entity '{id}'.", nameof(id));
    }

    /// <summary>The constraint with the id <paramref name="id"/>.</summary>
    /// <exception cref="ArgumentException">No constraint has that id.</exception>
    public SketchConstraint Constraint(string id)
    {
        LayerArgumentNullException.ThrowIfNull(id);
        return _constraintById.TryGetValue(id, out var constraint) ? constraint : throw new LayerArgumentException($"The sketch has no constraint '{id}'.", nameof(id));
    }

    /// <summary>The position of a point: a point entity's id, or an entity's point (<c>"bottom.start"</c>, <c>"arc1.center"</c>).</summary>
    /// <exception cref="ArgumentException"><paramref name="point"/> names no point.</exception>
    public Point2D Position(string point)
    {
        var (entity, index) = ResolvePoint(point, nameof(point));
        return entity.PointAt(index);
    }

    // ---- Entities ----

    /// <summary>A sketch with a point added at <paramref name="position"/>.</summary>
    public ConstrainedSketch Point(string id, Point2D position)
    {
        CheckFinite(position, nameof(position));
        return WithEntity(new SketchPoint(CheckNewId(id), position));
    }

    /// <summary>A sketch with a line segment added from <paramref name="start"/> to <paramref name="end"/> (its points <c>id.start</c>, <c>id.end</c>).</summary>
    public ConstrainedSketch Line(string id, Point2D start, Point2D end)
    {
        CheckFinite(start, nameof(start));
        CheckFinite(end, nameof(end));
        return WithEntity(new SketchLine(CheckNewId(id), start, end));
    }

    /// <summary>A sketch with a circle added (its centre <c>id.center</c>).</summary>
    /// <exception cref="ArgumentException"><paramref name="radius"/> isn't finite and more than zero.</exception>
    public ConstrainedSketch Circle(string id, Point2D center, double radius)
    {
        CheckFinite(center, nameof(center));
        if (!double.IsFinite(radius) || radius <= 0)
            throw new LayerArgumentOutOfRangeException(nameof(radius), radius, "A circle's radius must be finite and more than zero.");
        return WithEntity(new SketchCircle(CheckNewId(id), center, radius));
    }

    /// <summary>
    /// A sketch with an arc added, of centre <paramref name="center"/>, counter-clockwise from <paramref name="start"/> to
    /// <paramref name="end"/> (its points <c>id.center</c>, <c>id.start</c>, <c>id.end</c>). The solve makes the end as far
    /// from the centre as the start; drawn, they may differ.
    /// </summary>
    public ConstrainedSketch Arc(string id, Point2D center, Point2D start, Point2D end)
    {
        CheckFinite(center, nameof(center));
        CheckFinite(start, nameof(start));
        CheckFinite(end, nameof(end));
        return WithEntity(new SketchArc(CheckNewId(id), center, start, end));
    }

    /// <summary>
    /// A sketch with an ellipse added, of centre <paramref name="center"/>, its major axis running from the centre to
    /// <paramref name="majorAxisEnd"/>, and of minor radius <paramref name="minorRadius"/> (its points <c>id.center</c>,
    /// <c>id.major</c>; the minor radius is a variable of its own, as a circle's radius is).
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="majorAxisEnd"/> is <paramref name="center"/>, or <paramref name="minorRadius"/> isn't finite and more than zero.</exception>
    public ConstrainedSketch Ellipse(string id, Point2D center, Point2D majorAxisEnd, double minorRadius)
    {
        CheckEllipse(center, majorAxisEnd, minorRadius);
        return WithEntity(new SketchEllipse(CheckNewId(id), center, majorAxisEnd, minorRadius));
    }

    /// <summary>
    /// A sketch with an elliptical arc added: an arc of the ellipse <see cref="Ellipse"/> would make, counter-clockwise from
    /// <paramref name="start"/> to <paramref name="end"/> (its points <c>id.center</c>, <c>id.major</c>, <c>id.start</c>,
    /// <c>id.end</c>). The solve puts the start and end on the ellipse; drawn, they may be off it.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="majorAxisEnd"/> is <paramref name="center"/>, or <paramref name="minorRadius"/> isn't finite and more than zero.</exception>
    public ConstrainedSketch EllipseArc(string id, Point2D center, Point2D majorAxisEnd, double minorRadius, Point2D start, Point2D end)
    {
        CheckEllipse(center, majorAxisEnd, minorRadius);
        CheckFinite(start, nameof(start));
        CheckFinite(end, nameof(end));
        return WithEntity(new SketchEllipseArc(CheckNewId(id), center, majorAxisEnd, minorRadius, start, end));
    }

    /// <summary>
    /// A sketch with a spline added (unit 19D2): a clamped, non-rational B-spline of degree <paramref name="degree"/>
    /// controlled by <paramref name="controlPoints"/>, with uniform knots, which starts at the first control point and ends
    /// at the last, leaving and arriving along the control polygon's end legs. Its control points are sketch points,
    /// <c>id.start</c>, <c>id.p1</c>, …, <c>id.end</c>, which the solve moves and every point constraint takes; the spline
    /// itself takes <see cref="On"/>, <see cref="Fix(string, string)"/> and, at its ends, <see cref="Tangent"/>.
    /// </summary>
    /// <exception cref="ArgumentException">
    /// <paramref name="degree"/> isn't from 1 to 9, or there are fewer than <paramref name="degree"/> + 1 control points,
    /// or one isn't finite.
    /// </exception>
    public ConstrainedSketch Spline(string id, IEnumerable<Point2D> controlPoints, int degree = 3)
    {
        LayerArgumentNullException.ThrowIfNull(controlPoints);
        if (degree < 1 || degree > Solving.SplineBasis.MaxDegree)
            throw new LayerArgumentOutOfRangeException(nameof(degree), degree, $"A spline's degree must be from 1 to {Solving.SplineBasis.MaxDegree}.");
        var points = controlPoints.ToImmutableArray();
        if (points.Length < degree + 1)
            throw new LayerArgumentException($"A spline of degree {degree} needs at least {degree + 1} control points, not {points.Length}.", nameof(controlPoints));
        foreach (var point in points)
            CheckFinite(point, nameof(controlPoints));
        return WithEntity(new SketchSpline(CheckNewId(id), points, degree));
    }

    // ---- Constraints ----

    /// <summary>A sketch where two points must be at the same place.</summary>
    public ConstrainedSketch Coincident(string id, string first, string second)
    {
        ResolvePoint(first, nameof(first));
        ResolvePoint(second, nameof(second));
        if (first == second)
            throw new LayerArgumentException($"A point can't be made coincident with itself ('{first}').", nameof(second));
        return WithConstraint(id, SketchConstraintKind.Coincident, [first, second]);
    }

    /// <summary>
    /// A sketch where a point must lie on a line's infinite line, a circle, an arc's circle, an ellipse or an elliptical
    /// arc's ellipse; with <paramref name="withinEnds"/>, also between the line's or arc's ends, which the solve checks once
    /// it has converged (it isn't an equation): if the point ends outside, the solve fails with
    /// <see cref="SketchingDiagnostics.Unsatisfied"/>. On a spline, the point is always between its ends, whatever
    /// <paramref name="withinEnds"/> says (a spline has no extension to lie on), and the solve finds where along it: the
    /// point's parameter on the spline is one more unknown.
    /// </summary>
    public ConstrainedSketch On(string id, string point, string curve, bool withinEnds = false)
    {
        ResolvePoint(point, nameof(point));
        var entity = ResolveEntity(curve, nameof(curve));
        if (entity is SketchPoint)
            throw new LayerArgumentException($"'{curve}' is a point; a point is put on another with Coincident.", nameof(curve));
        if (withinEnds && entity is SketchCircle or SketchEllipse)
            throw new LayerArgumentException($"'{curve}' is {KindName(entity)}, which has no ends.", nameof(withinEnds));
        return WithConstraint(id, SketchConstraintKind.On, [point, curve], withinEnds: withinEnds);
    }

    /// <summary>A sketch where a line, or an ellipse's major axis, must be horizontal (along the plane's x axis).</summary>
    public ConstrainedSketch Horizontal(string id, string line)
    {
        ResolveAxis(line, nameof(line));
        return WithConstraint(id, SketchConstraintKind.Horizontal, [line]);
    }

    /// <summary>A sketch where two points must be at the same y.</summary>
    public ConstrainedSketch Horizontal(string id, string first, string second) => TwoPoints(id, SketchConstraintKind.Horizontal, first, second);

    /// <summary>A sketch where a line, or an ellipse's major axis, must be vertical (along the plane's y axis).</summary>
    public ConstrainedSketch Vertical(string id, string line)
    {
        ResolveAxis(line, nameof(line));
        return WithConstraint(id, SketchConstraintKind.Vertical, [line]);
    }

    /// <summary>A sketch where two points must be at the same x.</summary>
    public ConstrainedSketch Vertical(string id, string first, string second) => TwoPoints(id, SketchConstraintKind.Vertical, first, second);

    /// <summary>A sketch where two lines must be parallel, pointing the same way or opposite ways (an ellipse's major axis is a line here).</summary>
    public ConstrainedSketch Parallel(string id, string first, string second) => TwoLines(id, SketchConstraintKind.Parallel, first, second);

    /// <summary>A sketch where two lines must be perpendicular (an ellipse's major axis is a line here).</summary>
    public ConstrainedSketch Perpendicular(string id, string first, string second) => TwoLines(id, SketchConstraintKind.Perpendicular, first, second);

    /// <summary>A sketch where two lines must lie on one infinite line (an ellipse's major axis is a line here, from its centre).</summary>
    public ConstrainedSketch Collinear(string id, string first, string second) => TwoLines(id, SketchConstraintKind.Collinear, first, second);

    /// <summary>
    /// A sketch where two curves must be tangent. Given two entities, a line and a circle or arc, or two circles or arcs,
    /// they touch on the side they are drawn on (the line on the side of the centre it is drawn; two circles outside each
    /// other or one inside the other, as drawn). Given two end points (<c>"top.end"</c>, <c>"arc1.start"</c>) of a line
    /// and an arc, or of two arcs, the curves are tangent there: the line along the arc's tangent at the arc's end point,
    /// or the two arcs' radii through their end points in line. A spline is tangent only at its ends, given as end points
    /// (<c>"s.start"</c>, <c>"s.end"</c>), to a line's, an arc's, an elliptical arc's or another spline's end: its end leg,
    /// from its end control point to the next, along the line, along the arc's or elliptical arc's tangent there, or along
    /// the other spline's end leg. Join the end points with <see cref="Coincident"/> too.
    /// An ellipse or elliptical arc is tangent to a line as a circle is; to a circle, an arc or another ellipse only at a
    /// point the two have in common by the constraints (ends joined, or a point <see cref="On"/> both): with none, the
    /// solve fails with <see cref="SketchingDiagnostics.Unsatisfied"/>, as no equation of + − × ÷ and √ says where they touch.
    /// </summary>
    public ConstrainedSketch Tangent(string id, string first, string second)
    {
        LayerArgumentNullException.ThrowIfNull(first);
        LayerArgumentNullException.ThrowIfNull(second);
        if (first.Contains('.') || second.Contains('.'))
        {
            var (a, ai) = ResolvePoint(first, nameof(first));
            var (b, bi) = ResolvePoint(second, nameof(second));
            CheckEnd(first, a, ai, nameof(first));
            CheckEnd(second, b, bi, nameof(second));
            if (a is SketchLine && b is SketchLine)
                throw new LayerArgumentException($"'{first}' and '{second}' are both lines' ends; two lines tangent at an end are Parallel (or Collinear).", nameof(second));
            if (a is SketchSpline && b is SketchSpline && ReferenceEquals(a, b))
                throw new LayerArgumentException($"'{first}' and '{second}' are ends of the same spline; a closed spline isn't supported.", nameof(second));
            if (ReferenceEquals(a, b))
                throw new LayerArgumentException($"'{first}' and '{second}' are ends of the same curve.", nameof(second));
        }
        else
        {
            var a = ResolveEntity(first, nameof(first));
            var b = ResolveEntity(second, nameof(second));
            if (a is SketchSpline || b is SketchSpline)
                throw new LayerArgumentException($"A spline is tangent only at its ends, not along it: name its end point ('{(a is SketchSpline ? first : second)}.start' or '{(a is SketchSpline ? first : second)}.end') and the other curve's end point.", a is SketchSpline ? nameof(first) : nameof(second));
            if (a is SketchPoint || b is SketchPoint || (a is SketchLine && b is SketchLine))
                throw new LayerArgumentException($"Tangent takes a line and a curve, or two curves (circles, arcs, ellipses, elliptical arcs), or two curves' end points; not '{first}' ({KindName(a)}) and '{second}' ({KindName(b)}).", nameof(second));
            if (first == second)
                throw new LayerArgumentException($"A curve can't be made tangent to itself ('{first}').", nameof(second));
        }

        return WithConstraint(id, SketchConstraintKind.Tangent, [first, second]);
    }

    /// <summary>A sketch where two lines must be of equal length, or two circles or arcs of equal radius.</summary>
    public ConstrainedSketch Equal(string id, string first, string second)
    {
        var a = ResolveEntity(first, nameof(first));
        var b = ResolveEntity(second, nameof(second));
        bool lines = a is SketchLine && b is SketchLine;
        bool round = a is SketchCircle or SketchArc && b is SketchCircle or SketchArc;
        if (!lines && !round)
            throw new LayerArgumentException($"Equal takes two lines or two circles or arcs, not '{first}' ({KindName(a)}) and '{second}' ({KindName(b)}).", nameof(second));
        if (first == second)
            throw new LayerArgumentException($"An entity can't be made equal to itself ('{first}').", nameof(second));
        return WithConstraint(id, SketchConstraintKind.Equal, [first, second]);
    }

    /// <summary>A sketch where two circles, arcs, ellipses or elliptical arcs must have the same centre.</summary>
    public ConstrainedSketch Concentric(string id, string first, string second)
    {
        ResolveCentred(first, nameof(first));
        ResolveCentred(second, nameof(second));
        if (first == second)
            throw new LayerArgumentException($"A curve can't be made concentric with itself ('{first}').", nameof(second));
        return WithConstraint(id, SketchConstraintKind.Concentric, [first, second]);
    }

    /// <summary>
    /// A sketch where a point must be at the middle of a line, or of an arc (on it, halfway round from its start to its
    /// end; the solve checks it is that middle and not the opposite point), or of an elliptical arc (halfway by the
    /// ellipse's parameter: where the line from the centre through the middle of the chord meets it, on the arc).
    /// </summary>
    public ConstrainedSketch Midpoint(string id, string point, string curve)
    {
        ResolvePoint(point, nameof(point));
        var entity = ResolveEntity(curve, nameof(curve));
        if (entity is not (SketchLine or SketchArc or SketchEllipseArc))
            throw new LayerArgumentException($"Midpoint takes a line, an arc or an elliptical arc, not '{curve}' ({KindName(entity)}).", nameof(curve));
        return WithConstraint(id, SketchConstraintKind.Midpoint, [point, curve]);
    }

    /// <summary>A sketch where two points must be symmetric about a line (its infinite line), an ellipse's major axis (its infinite line) or a point.</summary>
    public ConstrainedSketch Symmetric(string id, string first, string second, string about)
    {
        ResolvePoint(first, nameof(first));
        ResolvePoint(second, nameof(second));
        LayerArgumentNullException.ThrowIfNull(about);
        if (about.Contains('.') || _entityById.TryGetValue(about, out var e) && e is SketchPoint)
            ResolvePoint(about, nameof(about));
        else
            ResolveAxis(about, nameof(about), "a line, an ellipse or a point");
        if (first == second)
            throw new LayerArgumentException($"A point can't be made symmetric with itself ('{first}').", nameof(second));
        return WithConstraint(id, SketchConstraintKind.Symmetric, [first, second, about]);
    }

    /// <summary>
    /// A sketch where a point (<c>"bottom.start"</c>, or a point entity's id) or a whole entity must stay where it is now
    /// (its position is kept in the constraint's <see cref="SketchConstraint.Anchor"/>, so moving it later doesn't move the
    /// fix).
    /// </summary>
    public ConstrainedSketch Fix(string id, string target)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        SketchEntity anchor;
        if (target.Contains('.'))
        {
            var (entity, index) = ResolvePoint(target, nameof(target));
            anchor = new SketchPoint(target, entity.PointAt(index));
        }
        else
        {
            anchor = ResolveEntity(target, nameof(target));
        }

        return WithConstraint(id, SketchConstraintKind.Fix, [target], anchor: anchor);
    }

    /// <summary>A sketch where a point must be at <paramref name="at"/>.</summary>
    public ConstrainedSketch Fix(string id, string point, Point2D at)
    {
        ResolvePoint(point, nameof(point));
        CheckFinite(at, nameof(at));
        return WithConstraint(id, SketchConstraintKind.Fix, [point], anchor: new SketchPoint(point, at));
    }

    // ---- Copies: an entity held as an image of another (Swarf's request 36) ----

    /// <summary>
    /// A sketch where <paramref name="copy"/> is held as <paramref name="original"/> moved <paramref name="multiplier"/> times the
    /// vector of the line <paramref name="step"/>, from its start to its end: every point of the copy is the same point of
    /// the original so moved, a radius (or an ellipse's minor radius) the same. The copy's own equations (an arc's equal
    /// radii, an elliptical arc's ends on its ellipse) follow from the original's, so its coordinates are held exactly and
    /// it adds no freedom; the step line is an ordinary line, whose length and direction may be dimensioned or left to the
    /// solve, so that dimensioning a copy can set the spacing. Copies of one pattern share one step line, with k = 1, 2, ….
    /// </summary>
    /// <exception cref="ArgumentException">The copy and original are the same entity or of different kinds (a spline of
    /// another degree or count of control points), the copy is reference geometry or already another constraint's copy,
    /// the original is (through copies) a copy of the copy, <paramref name="step"/> isn't a line, or <paramref name="multiplier"/> is 0.</exception>
    public ConstrainedSketch Translated(string id, string copy, string original, string step, int multiplier)
    {
        CheckCopy(copy, original, multiplier);
        ResolveEntity<SketchLine>(step, nameof(step), "a line");
        return WithConstraint(id, SketchConstraintKind.Translated, [copy, original, step], multiplier: multiplier);
    }

    /// <summary>
    /// A sketch where <paramref name="copy"/> is held as <paramref name="original"/> turned <paramref name="multiplier"/> times
    /// <paramref name="angle"/> (counter-clockwise) about the point <paramref name="center"/>, as <see cref="Translated"/>
    /// holds a moved copy. The angle is a fixed value, which the solve never changes (<see cref="WithValue(string, Angle)"/> changes it): a
    /// dimension on a copy that would need it to change is a conflict or a redundancy naming this constraint, as any
    /// constraint's is.
    /// </summary>
    /// <exception cref="ArgumentException">As for <see cref="Translated"/>; or <paramref name="center"/> isn't a point.</exception>
    /// <exception cref="ArgumentOutOfRangeException">k times <paramref name="angle"/> is a whole number of turns, to within 1e-9° (the copy would lie on its original).</exception>
    public ConstrainedSketch Rotated(string id, string copy, string original, string center, Kerf.Geometry.Angle angle, int multiplier)
    {
        CheckCopy(copy, original, multiplier);
        ResolvePoint(center, nameof(center));
        // The solver works in degrees: the angle's, which are the number given when it was made in degrees
        double degrees = angle.Degrees;
        CheckTurn(degrees, multiplier, nameof(angle));
        return WithConstraint(id, SketchConstraintKind.Rotated, [copy, original, center], degrees, multiplier: multiplier);
    }

    /// <summary>
    /// A sketch where the line, circle or arc <paramref name="copy"/> is held as the offset of <paramref name="original"/>
    /// by <paramref name="distance"/> mm to its left as it runs (a line from its start to its end, a circle or arc
    /// counter-clockwise), negative to its right: a line parallel at that distance, a circle or arc concentric with its
    /// radius less the distance. So a positive distance shrinks a circle or arc, and takes a counter-clockwise loop inwards.
    /// With <see cref="SketchOffsetEnds.Moved"/>, each end of the copy is the original's end moved along its normal there:
    /// the copy adds no freedom, and the copies of curves meeting smoothly meet with no constraint. An end that
    /// <c>Meets</c> is held only on the offset curve, with one freedom along it, for a <see cref="Coincident"/> with a
    /// neighbour's copy at a corner. The distance is a fixed value, as <see cref="Rotated"/>'s angle is. An offset of an
    /// arc or circle by its radius or more fails the solve, <see cref="SketchingDiagnostics.Degenerate"/>, naming this constraint
    /// and the copy.
    /// </summary>
    /// <exception cref="ArgumentException">As for <see cref="Translated"/>; or the entities aren't lines, circles or arcs
    /// (an offset of an ellipse or a spline is neither), or a circle is given ends other than <see cref="SketchOffsetEnds.Moved"/>.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="distance"/> isn't finite.</exception>
    public ConstrainedSketch Offset(string id, string copy, string original, double distance, SketchOffsetEnds ends = SketchOffsetEnds.Moved)
    {
        CheckCopy(copy, original, 1);
        var entity = ResolveEntity(original, nameof(original));
        if (entity is not (SketchLine or SketchCircle or SketchArc))
            throw new LayerArgumentException($"'{original}' is {KindName(entity)}; an offset is of a line, a circle or an arc (an ellipse's or a spline's offset is neither).", nameof(original));
        if (!double.IsFinite(distance))
            throw new LayerArgumentOutOfRangeException(nameof(distance), distance, "An offset's distance must be finite.");
        if (!Enum.IsDefined(ends))
            throw new LayerArgumentOutOfRangeException(nameof(ends), ends, "Not one of SketchOffsetEnds.");
        if (entity is SketchCircle && ends != SketchOffsetEnds.Moved)
            throw new LayerArgumentException($"'{original}' is a circle, which has no ends.", nameof(ends));
        return WithConstraint(id, SketchConstraintKind.Offset, [copy, original], distance, ends: ends);
    }

    // A turn of k times the angle that is a whole number of turns puts the copy on its original, as k = 0 would
    // within 1e-9° of one, whatever unit the angle was given in (FromRadians(2π/3) is 120.00000000000001°)
    private const double WholeTurnTolerance = 1e-9;

    private static void CheckTurn(double degrees, int k, string parameter)
    {
        if (!double.IsFinite(degrees))
            throw new LayerArgumentOutOfRangeException(parameter, degrees, "An angle must be finite.");
        if (Math.Abs(Math.IEEERemainder(k * degrees, 360.0)) <= WholeTurnTolerance)
            throw new LayerArgumentOutOfRangeException(parameter, degrees,
                string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{k} times {degrees}° is a whole number of turns (to 1e-9°): the copy would lie on its original."));
    }

    // The checks every image constraint makes of its copy and original
    private void CheckCopy(string copy, string original, int k)
    {
        var a = ResolveEntity(copy, nameof(copy));
        var b = ResolveEntity(original, nameof(original));
        if (copy == original)
            throw new LayerArgumentException($"An entity can't be a copy of itself ('{copy}').", nameof(original));
        if (a.GetType() != b.GetType())
            throw new LayerArgumentException($"'{copy}' is {KindName(a)} and '{original}' {KindName(b)}: a copy is of the same kind as its original.", nameof(original));
        if (a is SketchSpline sa && b is SketchSpline sb && (sa.Degree != sb.Degree || sa.ControlPoints.Length != sb.ControlPoints.Length))
            throw new LayerArgumentException($"'{copy}' and '{original}' are splines of different degrees or counts of control points: a copy has its original's.", nameof(original));
        if (a.IsReference)
            throw new LayerArgumentException($"'{copy}' is reference geometry, which is fixed where it is; a copy is held by its original.", nameof(copy));
        if (k == 0)
            throw new LayerArgumentOutOfRangeException(nameof(k), k, "A copy is a whole number of steps or turns from its original, not 0 (it would lie on it).");
        if (CopiedBy(copy) is { } holder)
            throw new LayerArgumentException($"'{copy}' is already a copy, held by '{holder.Id}'; an entity is the copy of one constraint at most.", nameof(copy));
        // Following the original back through its own originals must never reach the copy: a cycle would leave every arc in it
        // without its own equation, and nothing holding its radii equal
        for (string at = original; CopiedBy(at) is { } up;)
        {
            at = up.References[1];
            if (at == copy)
                throw new LayerArgumentException($"'{original}' is itself, through copies, a copy of '{copy}': a copy can't be its own original's original.", nameof(original));
        }
    }

    // The image constraint holding 'entity' as its copy, if any
    internal SketchConstraint? CopiedBy(string entity)
    {
        foreach (var constraint in Constraints)
        {
            if (constraint.IsCopy && constraint.References[0] == entity)
                return constraint;
        }

        return null;
    }

    // ---- Dimensions: with a value they drive; without one they are driven and only measure ----

    /// <summary>
    /// A sketch with a driving distance of <paramref name="value"/> mm: between two points; from a point to a line's
    /// infinite line, on the side the point is drawn; or between two lines, from the first's start to the second's
    /// infinite line, on the side drawn (make the lines <see cref="Parallel"/> too).
    /// </summary>
    public ConstrainedSketch Distance(string id, string first, string second, double value) =>
        DistanceCore(id, first, second, CheckLength(value, nameof(value)));

    /// <summary>A sketch with a driven distance, as <see cref="Distance(string, string, string, double)"/> measures it.</summary>
    public ConstrainedSketch Distance(string id, string first, string second) => DistanceCore(id, first, second, null);

    /// <summary>A sketch with a driving distance along the plane's x axis between two points, the second on the side of the first it is drawn.</summary>
    public ConstrainedSketch HorizontalDistance(string id, string first, string second, double value) =>
        TwoPoints(id, SketchConstraintKind.HorizontalDistance, first, second, CheckLength(value, nameof(value)), false);

    /// <summary>A sketch with a driven distance along the plane's x axis between two points.</summary>
    public ConstrainedSketch HorizontalDistance(string id, string first, string second) =>
        TwoPoints(id, SketchConstraintKind.HorizontalDistance, first, second, null, true);

    /// <summary>A sketch with a driving distance along the plane's y axis between two points, the second on the side of the first it is drawn.</summary>
    public ConstrainedSketch VerticalDistance(string id, string first, string second, double value) =>
        TwoPoints(id, SketchConstraintKind.VerticalDistance, first, second, CheckLength(value, nameof(value)), false);

    /// <summary>A sketch with a driven distance along the plane's y axis between two points.</summary>
    public ConstrainedSketch VerticalDistance(string id, string first, string second) =>
        TwoPoints(id, SketchConstraintKind.VerticalDistance, first, second, null, true);

    /// <summary>A sketch where a line must be <paramref name="value"/> mm long.</summary>
    public ConstrainedSketch Length(string id, string line, double value) => LineDimension(id, line, CheckLength(value, nameof(value)));

    /// <summary>A sketch with a driven length of a line.</summary>
    public ConstrainedSketch Length(string id, string line) => LineDimension(id, line, null);

    /// <summary>A sketch where a circle's or arc's radius must be <paramref name="value"/> mm.</summary>
    public ConstrainedSketch Radius(string id, string curve, double value) => RoundDimension(id, SketchConstraintKind.Radius, curve, CheckLength(value, nameof(value)));

    /// <summary>A sketch with a driven radius of a circle or arc.</summary>
    public ConstrainedSketch Radius(string id, string curve) => RoundDimension(id, SketchConstraintKind.Radius, curve, null);

    /// <summary>A sketch where a circle's or arc's diameter must be <paramref name="value"/> mm.</summary>
    public ConstrainedSketch Diameter(string id, string curve, double value) => RoundDimension(id, SketchConstraintKind.Diameter, curve, CheckLength(value, nameof(value)));

    /// <summary>A sketch with a driven diameter of a circle or arc.</summary>
    public ConstrainedSketch Diameter(string id, string curve) => RoundDimension(id, SketchConstraintKind.Diameter, curve, null);

    /// <summary>A sketch where an ellipse's or elliptical arc's major radius, |major − centre|, must be <paramref name="value"/> mm.</summary>
    public ConstrainedSketch MajorRadius(string id, string ellipse, double value) =>
        EllipseDimension(id, SketchConstraintKind.MajorRadius, ellipse, CheckLength(value, nameof(value)));

    /// <summary>A sketch with a driven major radius of an ellipse or elliptical arc.</summary>
    public ConstrainedSketch MajorRadius(string id, string ellipse) => EllipseDimension(id, SketchConstraintKind.MajorRadius, ellipse, null);

    /// <summary>A sketch where an ellipse's or elliptical arc's minor radius must be <paramref name="value"/> mm.</summary>
    public ConstrainedSketch MinorRadius(string id, string ellipse, double value) =>
        EllipseDimension(id, SketchConstraintKind.MinorRadius, ellipse, CheckLength(value, nameof(value)));

    /// <summary>A sketch with a driven minor radius of an ellipse or elliptical arc.</summary>
    public ConstrainedSketch MinorRadius(string id, string ellipse) => EllipseDimension(id, SketchConstraintKind.MinorRadius, ellipse, null);

    /// <summary>
    /// A sketch where the angle from the first line's direction (start to end) to the second's, counter-clockwise, must
    /// be <paramref name="angle"/>, taken modulo 360°: the sense is kept, so 30° and -30° differ, and so do 30° and 210°
    /// (the second line reversed). An ellipse's major axis is a line here, from its centre to its end. The solver is given
    /// the angle's degrees.
    /// </summary>
    public ConstrainedSketch Angle(string id, string first, string second, Kerf.Geometry.Angle angle) => AngleCore(id, first, second, angle.Degrees);

    /// <summary>A sketch with a driven angle between two lines, measured as <see cref="Angle(string, string, string, Kerf.Geometry.Angle)"/> sets it, in (-180°, 180°].</summary>
    public ConstrainedSketch Angle(string id, string first, string second) => AngleCore(id, first, second, null);

    /// <summary>A sketch where an arc must sweep <paramref name="angle"/> counter-clockwise from its start to its end, more than 0° and less than 360°.</summary>
    public ConstrainedSketch SweepAngle(string id, string arc, Kerf.Geometry.Angle angle)
    {
        double degrees = angle.Degrees;
        if (degrees <= 0 || degrees >= 360)
            throw new LayerArgumentOutOfRangeException(nameof(angle), angle, "An arc's sweep must be more than 0° and less than 360°.");
        return SweepCore(id, arc, degrees);
    }

    /// <summary>A sketch with a driven sweep of an arc, in [0°, 360°).</summary>
    public ConstrainedSketch SweepAngle(string id, string arc) => SweepCore(id, arc, null);

    // ---- Changes ----

    /// <summary>A sketch with a point drawn at <paramref name="position"/> instead (<c>"bottom.start"</c>, or a point entity's id).</summary>
    /// <exception cref="ArgumentException">The point is projected geometry's (<see cref="SketchEntity.IsReference"/>), which doesn't move.</exception>
    public ConstrainedSketch WithPoint(string point, Point2D position)
    {
        var (entity, index) = ResolvePoint(point, nameof(point));
        CheckFinite(position, nameof(position));
        CheckNotReference(entity, nameof(point));
        int count = entity.CoordinateCount;
        Span<double> c = count <= 16 ? stackalloc double[16] : new double[count];
        Coordinates(entity, c);
        c[2 * index] = position.X;
        c[2 * index + 1] = position.Y;
        return Replace(entity, entity.With(c[..count]));
    }

    /// <summary>A sketch with a circle drawn with radius <paramref name="radius"/> instead.</summary>
    /// <exception cref="ArgumentException">The circle is projected geometry (<see cref="SketchEntity.IsReference"/>), which doesn't move.</exception>
    public ConstrainedSketch WithRadius(string circle, double radius)
    {
        var entity = ResolveEntity<SketchCircle>(circle, nameof(circle), "a circle");
        if (!double.IsFinite(radius) || radius <= 0)
            throw new LayerArgumentOutOfRangeException(nameof(radius), radius, "A circle's radius must be finite and more than zero.");
        CheckNotReference(entity, nameof(circle));
        return Replace(entity, new SketchCircle(entity.Id, entity.Center, radius));
    }

    /// <summary>A sketch with an ellipse or elliptical arc drawn with minor radius <paramref name="minorRadius"/> instead.</summary>
    /// <exception cref="ArgumentException">The ellipse is projected geometry (<see cref="SketchEntity.IsReference"/>), which doesn't move.</exception>
    public ConstrainedSketch WithMinorRadius(string ellipse, double minorRadius)
    {
        var entity = ResolveEntity(ellipse, nameof(ellipse));
        if (entity is not IEllipse)
            throw new LayerArgumentException($"'{ellipse}' is {KindName(entity)}; this takes an ellipse or an elliptical arc.", nameof(ellipse));
        if (!double.IsFinite(minorRadius) || minorRadius <= 0)
            throw new LayerArgumentOutOfRangeException(nameof(minorRadius), minorRadius, "An ellipse's minor radius must be finite and more than zero.");
        CheckNotReference(entity, nameof(ellipse));
        Span<double> c = stackalloc double[16];
        int count = Coordinates(entity, c);
        c[count - 1] = minorRadius;
        return Replace(entity, entity.With(c[..count]));
    }

    /// <summary>
    /// A sketch where the dimension <paramref name="id"/> (a distance, length, radius or diameter) drives, with the value
    /// <paramref name="value"/> in millimeters; or where the <see cref="Offset"/> <paramref name="id"/> has that distance.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="id"/> isn't a dimension or an offset, or is an angle's (give an <see cref="Kerf.Geometry.Angle"/>).</exception>
    public ConstrainedSketch WithValue(string id, double value)
    {
        var constraint = Constraint(id);
        if (!constraint.IsDimension && constraint.Kind is not (SketchConstraintKind.Rotated or SketchConstraintKind.Offset))
            throw new LayerArgumentException($"'{id}' is a {constraint.Kind} constraint, not a dimension.", nameof(id));
        if (constraint.IsAngular)
            throw new LayerArgumentException($"'{id}' is an angle ({constraint.Kind}): give an Angle, not a number.", nameof(value));
        return WithNumber(constraint, value);
    }

    /// <summary>
    /// A sketch where the angle dimension <paramref name="id"/> (an <see cref="Angle(string, string, string, Kerf.Geometry.Angle)"/> or a
    /// <see cref="SweepAngle(string, string, Kerf.Geometry.Angle)"/>) drives, with the value <paramref name="angle"/>; or where the
    /// <see cref="Rotated"/> <paramref name="id"/> turns by it. The solver is given the angle's degrees.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="id"/> isn't an angle's dimension or a rotated copy.</exception>
    public ConstrainedSketch WithValue(string id, Kerf.Geometry.Angle angle)
    {
        var constraint = Constraint(id);
        if (!constraint.IsAngular)
            throw new LayerArgumentException($"'{id}' is a {constraint.Kind} constraint, not an angle: give a number of millimeters.", nameof(id));
        return WithNumber(constraint, angle.Degrees);
    }

    private ConstrainedSketch WithNumber(SketchConstraint constraint, double value)
    {
        switch (constraint.Kind)
        {
            case SketchConstraintKind.Rotated:
                CheckTurn(value, constraint.Multiplier, nameof(value));
                break;
            case SketchConstraintKind.Offset:
                if (!double.IsFinite(value))
                    throw new LayerArgumentOutOfRangeException(nameof(value), value, "An offset's distance must be finite.");
                break;
            case SketchConstraintKind.Angle:
                if (!double.IsFinite(value))
                    throw new LayerArgumentOutOfRangeException(nameof(value), value, "An angle must be finite.");
                break;
            case SketchConstraintKind.SweepAngle:
                if (!double.IsFinite(value) || value <= 0 || value >= 360)
                    throw new LayerArgumentOutOfRangeException(nameof(value), value, "An arc's sweep must be more than 0° and less than 360°.");
                break;
            default:
                CheckLength(value, nameof(value));
                break;
        }

        return ReplaceConstraint(constraint, constraint.WithValue(value, isDriven: false));
    }

    /// <summary>A sketch where the dimension <paramref name="id"/> is driven: it measures, and no longer constrains.</summary>
    public ConstrainedSketch AsDriven(string id)
    {
        var constraint = Constraint(id);
        if (!constraint.IsDimension)
            throw new LayerArgumentException($"'{id}' is a {constraint.Kind} constraint, not a dimension.", nameof(id));
        return ReplaceConstraint(constraint, constraint.WithValue(null, isDriven: true));
    }

    /// <summary>A sketch without the entity or constraint <paramref name="id"/>.</summary>
    /// <exception cref="ArgumentException">Nothing has that id, or constraints still name the entity (remove them first).</exception>
    public ConstrainedSketch Remove(string id)
    {
        LayerArgumentNullException.ThrowIfNull(id);
        if (_constraintById.TryGetValue(id, out var constraint))
            return new(Frame, Entities, Constraints.Remove(constraint), _entityById, _constraintById.Remove(id), tags: _tags, derived: _derived);
        if (IsDerived(id))
            return WithoutDerived(id);
        var entity = Entity(id);
        string[] users = [.. Constraints.Where(c => c.References.Any(r => r == id || r.StartsWith(id + ".", StringComparison.Ordinal))).Select(c => c.Id),
                          .. DerivedNaming(id)];
        if (users.Length > 0)
            throw new LayerArgumentException($"'{id}' is named by {string.Join(", ", users.Select(u => $"'{u}'"))}; remove those first.", nameof(id));
        return new(Frame, Entities.Remove(entity), Constraints, _entityById.Remove(id), _constraintById, tags: WithoutTagsOn(id), derived: _derived);
    }

    // ---- Solving ----

    /// <summary>
    /// Solves the sketch from where it is drawn: Newton's method with Levenberg–Marquardt damping, to the nearest
    /// positions where every constraint holds within <see cref="Tolerance"/>, deterministically (the same numbers, bit for
    /// bit, on every platform and runtime Kerf runs on; decision 2482). A success carries the solved geometry and the
    /// driven dimensions; a failure says why (<see cref="SketchingDiagnostics"/>) and carries the last positions reached
    /// (<see cref="Result{T}.TryGetInvalid"/>). What the solve reports is the result's diagnostics, each naming the
    /// constraints and entities it concerns (<see cref="Diagnostic.Ids"/>). It obeys the cancellation in force
    /// (<see cref="Cancellation.Current"/>), at every step of the solve and of the search for a conflict.
    /// </summary>
    /// <exception cref="OperationCanceledException">The cancellation in force was cancelled.</exception>
    public Result<SketchSolution> Solve() => Solving.SketchSolver.Solve(this);

    /// <summary>
    /// Solves the sketch as <see cref="Solve()"/> does, with points pulled towards targets (<see cref="SketchSolveOptions.Drags"/>):
    /// each dragged point goes as near its target as the constraints allow, and everything else then moves as little as it
    /// can from where it is now. A point the constraints hold doesn't move, and the solve still succeeds. A drag isn't a
    /// constraint: it never makes a sketch fail, and isn't in the residuals. Solving the last frame's
    /// <see cref="SketchSolution.Sketch"/> with the next target is how a view drags a point (sketching/docs/dragging.md).
    /// With no drags it is <see cref="Solve()"/>, bit for bit. It obeys <paramref name="cancellationToken"/> if it is given
    /// one, else the cancellation in force (<see cref="Cancellation.Current"/>), at every step: a view dragging a point
    /// can stop the last frame's solve when the next begins.
    /// </summary>
    /// <exception cref="ArgumentException">A drag names no point of the sketch, a point is dragged twice, or a target isn't finite.</exception>
    /// <exception cref="OperationCanceledException">The solve was cancelled.</exception>
    public Result<SketchSolution> Solve(SketchSolveOptions options, CancellationToken cancellationToken = default)
    {
        LayerArgumentNullException.ThrowIfNull(options);
        if (!cancellationToken.CanBeCanceled)
            return Solving.SketchSolver.Solve(this, options);
        // The solve's steps read the cancellation in force, so a token of its own is put in force for it
        using (Cancellation.Use(cancellationToken))
            return Solving.SketchSolver.Solve(this, options);
    }

    // ---- The solver's view ----

    internal bool TryGetEntity(string id, out SketchEntity entity) => _entityById.TryGetValue(id, out entity!);

    internal bool TryGetConstraint(string id, out SketchConstraint constraint) => _constraintById.TryGetValue(id, out constraint!);

    // The patterns solves work out from the structure, kept for the next solve of a sketch with the same structure (the
    // sketch with other positions or dimension values shares it; unit 17C). A solve checks a pattern matches before use.
    internal Solving.SolveStructure Structure => _structure;

    // The sketch with these entities, by id, in place of its own (the solved positions)
    internal ConstrainedSketch WithEntities(ImmutableArray<SketchEntity> entities)
    {
        var byId = _entityById.ToBuilder();
        foreach (var e in entities)
            byId[e.Id] = e;
        return new(Frame, entities, Constraints, byId.ToImmutable(), _constraintById, _structure, tags: _tags, derived: _derived);
    }

    // The sketch with only the constraints 'keep' marks, in their order, and every entity: what removing each of the
    // others in turn gives, made at once (unit 17F: the search for a conflict makes many, and removing hundreds one at a
    // time copied the list each time). A structure of its own, as a removal gives.
    internal ConstrainedSketch Keeping(Func<SketchConstraint, bool> keep)
    {
        var kept = ImmutableArray.CreateBuilder<SketchConstraint>();
        var byId = ImmutableDictionary.CreateBuilder<string, SketchConstraint>(StringComparer.Ordinal);
        foreach (var constraint in Constraints)
        {
            if (!keep(constraint))
                continue;
            kept.Add(constraint);
            byId.Add(constraint.Id, constraint);
        }

        return new(Frame, Entities, kept.ToImmutable(), _entityById, byId.ToImmutable(), tags: _tags, derived: _derived);
    }

    // An entity's coordinates, in PointNames' order, then a circle's or ellipse's radius; their count
    internal static int Coordinates(SketchEntity entity, Span<double> c)
    {
        int count = 0;
        for (int i = 0; i < entity.PointNames.Length; i++)
        {
            var p = entity.PointAt(i);
            c[count++] = p.X;
            c[count++] = p.Y;
        }

        if (entity.ScalarCount > 0)
            c[count++] = entity.Scalar;
        return count;
    }

    // A point reference: a point entity's id, or "id.name" with name one of the entity's points
    internal (SketchEntity Entity, int Index) ResolvePoint(string reference, string parameter)
    {
        LayerArgumentNullException.ThrowIfNull(reference, parameter);
        int dot = reference.IndexOf('.');
        if (dot < 0 && IsDerived(reference))
            throw new LayerArgumentException($"'{reference}' is a derived point, found after solving (decision 84007): constraints and dimensions can't name it, "
                                        + "and its position is the solution's (SketchSolution.Position).", parameter);
        if (dot < 0)
        {
            if (!_entityById.TryGetValue(reference, out var e))
                throw new LayerArgumentException($"The sketch has no point '{reference}'.", parameter);
            if (e is not SketchPoint)
                throw new LayerArgumentException($"'{reference}' is {KindName(e)}, not a point; name one of its points ({string.Join(", ", PointIds(e))}).", parameter);
            return (e, 0);
        }

        string id = reference[..dot], name = reference[(dot + 1)..];
        if (!_entityById.TryGetValue(id, out var entity))
            throw new LayerArgumentException($"The sketch has no entity '{id}' (in '{reference}').", parameter);
        var names = entity.PointNames;
        for (int i = 0; i < names.Length; i++)
        {
            if (names[i].Length > 0 && names[i] == name)
                return (entity, i);
        }

        throw new LayerArgumentException($"'{reference}' isn't a point: {KindName(entity)} '{id}' has {(entity is SketchPoint ? "no points of its own (name it by its id)" : string.Join(", ", PointIds(entity)))}.", parameter);
    }

    internal static string KindName(SketchEntity entity) => entity switch
    {
        SketchPoint => "a point",
        SketchLine => "a line",
        SketchCircle => "a circle",
        SketchEllipse => "an ellipse",
        SketchEllipseArc => "an elliptical arc",
        SketchSpline => "a spline",
        _ => "an arc",
    };

    // ---- Helpers ----

    private static IEnumerable<string> PointIds(SketchEntity e)
    {
        foreach (string name in e.PointNames.ToArray())
            yield return name.Length == 0 ? e.Id : e.Id + "." + name;
    }

    private SketchEntity ResolveEntity(string id, string parameter)
    {
        LayerArgumentNullException.ThrowIfNull(id, parameter);
        if (_entityById.TryGetValue(id, out var entity))
            return entity;
        throw new LayerArgumentException(id.Contains('.') ? $"'{id}' is a point; this takes an entity's id." : $"The sketch has no entity '{id}'.", parameter);
    }

    private T ResolveEntity<T>(string id, string parameter, string what) where T : SketchEntity
    {
        var entity = ResolveEntity(id, parameter);
        return entity as T ?? throw new LayerArgumentException($"'{id}' is {KindName(entity)}; this takes {what}.", parameter);
    }

    // A line, or an ellipse or elliptical arc for its major axis
    private SketchEntity ResolveAxis(string id, string parameter, string what = "a line or an ellipse (its major axis)")
    {
        var entity = ResolveEntity(id, parameter);
        return entity is SketchLine or IEllipse ? entity : throw new LayerArgumentException($"'{id}' is {KindName(entity)}; this takes {what}.", parameter);
    }

    private SketchEntity ResolveCentred(string id, string parameter)
    {
        var entity = ResolveEntity(id, parameter);
        return entity is SketchCircle or SketchArc or IEllipse ? entity
            : throw new LayerArgumentException($"'{id}' is {KindName(entity)}; this takes a circle, an arc, an ellipse or an elliptical arc.", parameter);
    }

    private static void CheckEllipse(Point2D center, Point2D major, double minorRadius)
    {
        CheckFinite(center, nameof(center));
        CheckFinite(major, nameof(major));
        if (center == major)
            throw new LayerArgumentException($"An ellipse's major axis must have a length: its end is its centre, ({center.X}, {center.Y}).", nameof(major));
        if (!double.IsFinite(minorRadius) || minorRadius <= 0)
            throw new LayerArgumentOutOfRangeException(nameof(minorRadius), minorRadius, "An ellipse's minor radius must be finite and more than zero.");
    }

    private SketchEntity ResolveRound(string id, string parameter)
    {
        var entity = ResolveEntity(id, parameter);
        return entity is SketchCircle or SketchArc ? entity : throw new LayerArgumentException($"'{id}' is {KindName(entity)}; this takes a circle or an arc.", parameter);
    }

    private static void CheckEnd(string reference, SketchEntity entity, int index, string parameter)
    {
        bool isEnd = entity is SketchLine || entity is SketchArc && index > 0 || entity is SketchEllipseArc && index > 1
                     || entity is SketchSpline s && (index == 0 || index == s.ControlPoints.Length - 1);
        if (!isEnd)
            throw new LayerArgumentException($"'{reference}' isn't a line's, arc's, elliptical arc's or spline's start or end.", parameter);
    }

    private string CheckNewId(string id, [CallerArgumentExpression(nameof(id))] string? parameter = null)
    {
        LayerArgumentNullException.ThrowIfNull(id, parameter);
        if (id.Length == 0 || string.IsNullOrWhiteSpace(id))
            throw new LayerArgumentException("An id can't be empty.", parameter);
        if (id.Contains('.'))
            throw new LayerArgumentException($"An id can't have a '.' ('{id}'): the '.' names an entity's points, as 'line.start'.", parameter);
        if (Contains(id))
            throw new LayerArgumentException($"The sketch already has an entity or constraint '{id}'.", parameter);
        return id;
    }

    private static void CheckFinite(Point2D point, string parameter)
    {
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y))
            throw new LayerArgumentException($"A position must be finite, not ({point.X}, {point.Y}).", parameter);
    }

    private static double CheckLength(double value, string parameter)
    {
        if (!double.IsFinite(value) || value < 0)
            throw new LayerArgumentOutOfRangeException(parameter, value, "A length, distance or radius must be finite and not negative.");
        return value;
    }

    private ConstrainedSketch WithEntity(SketchEntity entity) =>
        new(Frame, Entities.Add(entity), Constraints, _entityById.Add(entity.Id, entity), _constraintById, tags: _tags, derived: _derived);

    private ConstrainedSketch WithConstraint(string id, SketchConstraintKind kind, ImmutableArray<string> references, double? value = null,
                                             bool isDriven = false, bool withinEnds = false, SketchEntity? anchor = null,
                                             int multiplier = 0, SketchOffsetEnds ends = SketchOffsetEnds.Moved)
    {
        var constraint = new SketchConstraint(CheckNewId(id), kind, references, value, isDriven, withinEnds, anchor, multiplier, ends);
        return new(Frame, Entities, Constraints.Add(constraint), _entityById, _constraintById.Add(id, constraint), tags: _tags, derived: _derived);
    }

    private ConstrainedSketch Replace(SketchEntity old, SketchEntity replacement) =>
        new(Frame, Entities.Replace(old, replacement), Constraints, _entityById.SetItem(old.Id, replacement), _constraintById, _structure, tags: _tags, derived: _derived);

    // A driving dimension's new value keeps the structure; a dimension made driven changes it
    private ConstrainedSketch ReplaceConstraint(SketchConstraint old, SketchConstraint replacement) =>
        new(Frame, Entities, Constraints.Replace(old, replacement), _entityById, _constraintById.SetItem(old.Id, replacement),
            old.IsDriven == replacement.IsDriven ? _structure : null, tags: _tags, derived: _derived);

    private ConstrainedSketch TwoPoints(string id, SketchConstraintKind kind, string first, string second, double? value = null, bool isDriven = false)
    {
        ResolvePoint(first, nameof(first));
        ResolvePoint(second, nameof(second));
        if (first == second)
            throw new LayerArgumentException($"This takes two different points, not '{first}' twice.", nameof(second));
        return WithConstraint(id, kind, [first, second], value, isDriven);
    }

    private ConstrainedSketch TwoLines(string id, SketchConstraintKind kind, string first, string second, double? value = null, bool isDriven = false)
    {
        ResolveAxis(first, nameof(first));
        ResolveAxis(second, nameof(second));
        if (first == second)
            throw new LayerArgumentException($"This takes two different lines, not '{first}' twice.", nameof(second));
        return WithConstraint(id, kind, [first, second], value, isDriven);
    }

    private ConstrainedSketch DistanceCore(string id, string first, string second, double? value)
    {
        LayerArgumentNullException.ThrowIfNull(first);
        LayerArgumentNullException.ThrowIfNull(second);
        bool firstLine = !first.Contains('.') && _entityById.TryGetValue(first, out var a) && a is SketchLine;
        bool secondLine = !second.Contains('.') && _entityById.TryGetValue(second, out var b) && b is SketchLine;
        if (!firstLine)
            ResolvePoint(first, nameof(first));
        if (!secondLine)
            ResolvePoint(second, nameof(second));
        if (first == second)
            throw new LayerArgumentException($"A distance takes two different points or lines, not '{first}' twice.", nameof(second));
        return WithConstraint(id, SketchConstraintKind.Distance, [first, second], value, value is null);
    }

    private ConstrainedSketch LineDimension(string id, string line, double? value)
    {
        ResolveEntity<SketchLine>(line, nameof(line), "a line");
        return WithConstraint(id, SketchConstraintKind.Length, [line], value, value is null);
    }

    private ConstrainedSketch RoundDimension(string id, SketchConstraintKind kind, string curve, double? value)
    {
        ResolveRound(curve, nameof(curve));
        return WithConstraint(id, kind, [curve], value, value is null);
    }

    private ConstrainedSketch EllipseDimension(string id, SketchConstraintKind kind, string ellipse, double? value)
    {
        var entity = ResolveEntity(ellipse, nameof(ellipse));
        if (entity is not IEllipse)
            throw new LayerArgumentException($"'{ellipse}' is {KindName(entity)}; this takes an ellipse or an elliptical arc.", nameof(ellipse));
        return WithConstraint(id, kind, [ellipse], value, value is null);
    }

    private ConstrainedSketch AngleCore(string id, string first, string second, double? degrees) =>
        TwoLines(id, SketchConstraintKind.Angle, first, second, degrees, degrees is null);

    private ConstrainedSketch SweepCore(string id, string arc, double? degrees)
    {
        ResolveEntity<SketchArc>(arc, nameof(arc), "an arc");
        return WithConstraint(id, SketchConstraintKind.SweepAngle, [arc], degrees, degrees is null);
    }
}
