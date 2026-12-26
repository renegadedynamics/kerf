using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// How a sweep turns its sections along the path (<see cref="ModelSweepOptions.Frame"/>; kernel decision 3383). The
/// kernel's <c>SweepFrame</c> is an enum, so this one carries the layer's prefix.
/// </summary>
public abstract record ModelSweepFrame
{
    private ModelSweepFrame()
    {
    }

    /// <summary>
    /// The default: the rotation-minimizing frame, the section turning about the path's tangent no more than the path's
    /// bending makes it. Round a closed path the frame needn't come back as it set off (the path's holonomy); the turn it
    /// comes back by, wrapped into (−180°, 180°], is spread evenly along the path, so the sweep closes on itself
    /// (<see cref="SweepReport.ClosingTwist"/>).
    /// </summary>
    public static ModelSweepFrame MinimalTwist { get; } = new MinimalTwistFrame();

    /// <summary>
    /// The section keeps its attitude to <paramref name="direction"/> (a constant binormal): the frame turns only about the
    /// direction, following the path's heading, and the section keeps the tilt to the direction it has at the start. On a
    /// helix about the direction this is the helix's own Frenet frame, what a thread or a spring wants, and the section
    /// stays square to the path. Where the path's slope against the direction changes, the section is no longer square
    /// to the path, and the sweep holds less than the section's area times the path's length. The direction mustn't run
    /// along the path anywhere (<see cref="ModelingDiagnostics.SweepUpAlongPath"/>).
    /// </summary>
    /// <exception cref="ArgumentException">The direction has no length.</exception>
    public static ModelSweepFrame Up(Vector3D direction) =>
        direction.Magnitude > 0 && double.IsFinite(direction.Magnitude)
            ? new UpFrame(direction)
            : throw new LayerArgumentException("An up direction needs a finite, non-zero length.", nameof(direction));

    /// <summary>
    /// The section turns to face a rail: each point of the path paired with the rail's point at the same fraction
    /// of its length, the section's normal towards it. Where the rail's point lies ahead or behind, the section leans off
    /// square to the path (<see cref="ModelingDiagnostics.SweepTilted"/>), and where the rail passes near the path it turns over
    /// (<see cref="ModelingDiagnostics.SweepTurnsOver"/>); both are warnings.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="rail"/> is null.</exception>
    public static ModelSweepFrame Rail(IShape1D rail) =>
        new RailFrame(rail ?? throw new LayerArgumentNullException(nameof(rail)));

    internal sealed record MinimalTwistFrame : ModelSweepFrame
    {
        /// <inheritdoc/>
        public override string ToString() => "MinimalTwist";
    }

    internal sealed record UpFrame(Vector3D Direction) : ModelSweepFrame
    {
        /// <inheritdoc/>
        public override string ToString() => $"Up({Formatting.Number(Direction.X)}, {Formatting.Number(Direction.Y)}, {Formatting.Number(Direction.Z)})";
    }

    internal sealed record RailFrame(IShape1D Spine) : ModelSweepFrame
    {
        /// <inheritdoc/>
        public override string ToString() => "Rail";
    }
}

/// <summary>What a sweep does at a corner of its path, a join where the path turns or a turn at a knot inside one of its
/// edges (<see cref="ModelSweepOptions.Corners"/>; kernel decisions 3385 and 84606). A slight corner inside an edge, up to 5.7°
/// under <see cref="Refuse"/> and up to 10.3° beside a curved stretch under the others, may be swept through: the warning
/// <c>geometry.conversion-inexact</c> says how far it is smoothed over. For a corner that must be cut, give its legs as edges of their own.</summary>
public enum SweepCorners
{
    /// <summary>The default: a corner is refused (<see cref="ModelingDiagnostics.SweepCorner"/>), so none is filled by a
    /// rule nobody chose.</summary>
    Refuse,

    /// <summary>The section is turned round the corner, about the line through it square to the plane the corner turns in.</summary>
    Round,

    /// <summary>The two stretches either side of the corner are cut by the plane that halves it, and meet there: a miter.</summary>
    Mitered,
}

/// <summary>A corner of a sweep's path, and what was done at it.</summary>
/// <param name="Join">The join, from 0: the end of the path's edge of that index (the closing join of a closed path is the
/// last edge's); for a corner inside an edge (a curve of several legs joined into one), that edge's index.</param>
/// <param name="Point">Where.</param>
/// <param name="Angle">The angle the path's tangent turns by there.</param>
/// <param name="Treatment">What the sweep did: <see cref="SweepCorners.Round"/> or <see cref="SweepCorners.Mitered"/>.</param>
public sealed record SweepCornerReport(int Join, Point3D Point, Angle Angle, SweepCorners Treatment);

/// <summary>
/// What a sweep met along its path (<see cref="Swept{T}"/>), measured before it was built: the frame's twist, the tightest
/// bend against the sections' reach, and the corners (kernel decision 3387).
/// </summary>
/// <param name="Frame">The frame used.</param>
/// <param name="LargestTwist">The largest angle between the frame used and the rotation-minimizing frame carried from the
/// path's start, unwrapped as it accumulates, so it may be more than a turn (448° for Up on a steep helix): 0 (to rounding)
/// for <see cref="ModelSweepFrame.MinimalTwist"/> on an open path, its share of the closing twist on a closed one, what
/// the frame chose for the others.</param>
/// <param name="ClosingTwist">For <see cref="ModelSweepFrame.MinimalTwist"/> round a closed path, the turn spread along it,
/// in (−180°, 180°]; null otherwise.</param>
/// <param name="TightestRatio">At the tightest bend, the sections' reach towards the centre of curvature over the radius
/// there: under 1, or the sweep would have folded and been refused (<see cref="ModelingDiagnostics.SweepTooTight"/>); 1 where
/// the section reaches the centre, to within the tolerance, and doesn't pass it, so the sweep pinches there to a point or a
/// line on the bend's axis, as a horn torus does (kernel decision 3684). 0 on a path without bends.</param>
/// <param name="TightestRadius">The path's radius of curvature at the tightest bend (infinite on a path without bends).</param>
/// <param name="TightestExtent">The sections' reach towards the centre of curvature at the tightest bend.</param>
/// <param name="TightestAt">The distance along the path to the tightest bend.</param>
/// <param name="TightestPoint">The path's point at the tightest bend.</param>
/// <param name="Corners">The corners, in order along the path.</param>
/// <param name="LargestTilt">The largest angle between the section's normal and the path's tangent, the section placed
/// square to the path where it starts: 0 for <see cref="ModelSweepFrame.MinimalTwist"/>; under
/// <see cref="ModelSweepFrame.Up(Vector3D)"/> the tilt the section keeps where the path's slope against the direction
/// changes (8.5° at the end of a climbing spline), and along a <see cref="ModelSweepFrame.Rail(IShape1D)"/> the lean where the
/// rail's paired point lies ahead or behind, past 1° said as
/// <see cref="ModelingDiagnostics.SweepTilted"/>. Sampled, 64 to an edge.</param>
/// <param name="TiltPoint">Where <paramref name="LargestTilt"/> is, on the path.</param>
public sealed record SweepReport(ModelSweepFrame Frame, Angle LargestTwist, Angle? ClosingTwist, double TightestRatio, double TightestRadius,
                                 double TightestExtent, double TightestAt, Point3D TightestPoint, ImmutableArray<SweepCornerReport> Corners,
                                 Angle LargestTilt, Point3D TiltPoint)
{
    /// <summary>
    /// The fit tolerance the swept surfaces were given, mm, and which term set it: <see cref="ModelSweepOptions.Tolerance"/>
    /// as given, or the rule's (<see cref="ModelingTolerances.Sweep"/>, decision 3704). Surfaces a sweep makes exactly
    /// aren't fitted. A sweep of nothing states the one given or the rule's floor.
    /// </summary>
    public AppliedTolerance AppliedTolerance { get; init; }
}

/// <summary>A sweep's shape and its report (<see cref="Operations.Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/>).</summary>
/// <typeparam name="T">The shape's class: a <see cref="Part"/> from faces, a <see cref="Sketch"/> from curves.</typeparam>
/// <param name="Shape">What was swept.</param>
/// <param name="Report">What the sweep met.</param>
public sealed record Swept<T>(T Shape, SweepReport Report) : ISwept where T : ModelShape
{
    ISwept ISwept.Carrying(Func<ModelShape, ModelShape> carry) => this with { Shape = (T)carry(Shape) };

    ModelShape ISwept.Made => Shape;

    internal Swept<TOther> As<TOther>() where TOther : ModelShape => new(Shape.As<TOther>(), Report);
}

/// <summary>A sweep's value, whose shape carries the step's warnings as a shape returned would.</summary>
internal interface ISwept
{
    ISwept Carrying(Func<ModelShape, ModelShape> carry);

    /// <summary>The shape swept (for the assurance a call requires, decision 3430).</summary>
    ModelShape Made { get; }
}
