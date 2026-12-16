using System.Collections.Immutable;
using System.Globalization;
using Kerf.Modeling;
using Kerf.Topology;

namespace Kerf.Sketching;

/// <summary>
/// A point of a sketch found after solving, at a fraction of a curve's arc length (decision 84007): along the whole curve
/// (<see cref="ConstrainedSketch.PointAlong"/>), or between two points on it (<see cref="ConstrainedSketch.PointBetween"/>).
/// It doesn't split the curve, takes no part in the solve, and can be tagged as any point can.
/// </summary>
/// <param name="Id">Its id, in the sketch's ids.</param>
/// <param name="Curve">The curve it is on.</param>
/// <param name="From">Where the stretch it divides begins: a point of the sketch, or an earlier derived point; null for the
/// whole curve.</param>
/// <param name="To">Where the stretch ends; null for the whole curve.</param>
/// <param name="Fraction">The fraction of the stretch's arc length, from 0 to 1.</param>
public sealed record SketchDerivedPoint(string Id, string Curve, string? From, string? To, double Fraction);

public static partial class SketchingDiagnostics
{
    /// <summary>
    /// A derived point (<see cref="ConstrainedSketch.PointAlong"/>, <see cref="ConstrainedSketch.PointBetween"/>) couldn't be
    /// found on the solved geometry: its curve collapsed, or a point it is measured from isn't on the curve (a warning in
    /// the solve's diagnostics; asking the solution for the point then throws). Its ids are the point, then the curve; the
    /// value <c>distance</c> is how far a point is from the curve where that is why: <c>sketching.derived-point-failed</c>.
    /// </summary>
    public static DiagnosticCode DerivedPointFailed { get; } = new("sketching.derived-point-failed");
}

public sealed partial class ConstrainedSketch
{
    /// <summary>The points found after solving (<see cref="PointAlong"/>, <see cref="PointBetween"/>), in the order added.</summary>
    public ImmutableArray<SketchDerivedPoint> DerivedPoints => _derived;

    /// <summary>
    /// A sketch with a point found after each solve at <paramref name="fraction"/> of <paramref name="curve"/>'s arc length
    /// from its start, as the solution's edge for it runs (<see cref="SketchSolution.Edges()"/>): a line, arc, elliptical
    /// arc or spline from its start; a circle from the point on the sketch's +x side of its centre, counter-clockwise; an
    /// ellipse from the end of its major axis. It doesn't split the curve and takes no part in the solve: constraints can't
    /// name it. Its position is the solution's (<see cref="SketchSolution.Position"/>); it can be tagged, and
    /// <see cref="SketchSolution.ToCurve(bool)"/> carries its tags as a point along the curve's edge.
    /// </summary>
    /// <exception cref="ArgumentException">The id is taken or isn't an id; <paramref name="curve"/> isn't a curve of the
    /// sketch; or <paramref name="fraction"/> isn't from 0 to 1.</exception>
    public ConstrainedSketch PointAlong(string id, string curve, double fraction)
    {
        CheckNewId(id);
        CheckDerivedCurve(curve, nameof(curve));
        CheckDerivedFraction(fraction);
        return new(Frame, Entities, Constraints, _entityById, _constraintById, _structure, tags: _tags,
                   derived: _derived.Add(new SketchDerivedPoint(id, curve, null, null, fraction)));
    }

    /// <summary>
    /// A sketch with a point found after each solve at <paramref name="fraction"/> of the way along <paramref name="curve"/>
    /// from <paramref name="from"/> to <paramref name="to"/>, by arc length along the curve, not in a straight line: on an
    /// open curve towards <paramref name="to"/> whichever way that is; on a circle or ellipse the way it runs
    /// (counter-clockwise), across its start if that is between them. <paramref name="from"/> and <paramref name="to"/> are
    /// points of the sketch, or derived points added before, and must be on the curve once solved (within 1e-6), else the
    /// point isn't found (<see cref="SketchingDiagnostics.DerivedPointFailed"/>). Otherwise as <see cref="PointAlong"/>.
    /// </summary>
    /// <exception cref="ArgumentException">The id is taken or isn't an id; <paramref name="curve"/> isn't a curve of the
    /// sketch; <paramref name="from"/> or <paramref name="to"/> is no point of it; or <paramref name="fraction"/> isn't from
    /// 0 to 1.</exception>
    public ConstrainedSketch PointBetween(string id, string curve, string from, string to, double fraction)
    {
        CheckNewId(id);
        CheckDerivedCurve(curve, nameof(curve));
        CheckDerivedEnd(from, nameof(from));
        CheckDerivedEnd(to, nameof(to));
        CheckDerivedFraction(fraction);
        return new(Frame, Entities, Constraints, _entityById, _constraintById, _structure, tags: _tags,
                   derived: _derived.Add(new SketchDerivedPoint(id, curve, from, to, fraction)));
    }

    /// <summary>Whether <paramref name="id"/> is a derived point's.</summary>
    internal bool IsDerived(string id) => _derived.Any(d => d.Id == id);

    // The derived points that name an entity or its points, or another derived point
    private IEnumerable<string> DerivedNaming(string id) =>
        _derived.Where(d => d.Curve == id || Names(d.From, id) || Names(d.To, id)).Select(d => d.Id);

    private static bool Names(string? path, string id) => path is not null && (path == id || path.StartsWith(id + ".", StringComparison.Ordinal));

    private ConstrainedSketch WithoutDerived(string id)
    {
        string[] users = [.. _derived.Where(d => d.From == id || d.To == id).Select(d => d.Id)];
        if (users.Length > 0)
            throw new LayerArgumentException($"'{id}' is named by {string.Join(", ", users.Select(u => $"'{u}'"))}; remove those first.", nameof(id));
        return new(Frame, Entities, Constraints, _entityById, _constraintById, _structure, tags: WithoutTagsOn(id),
                   derived: _derived.RemoveAll(d => d.Id == id));
    }

    private void CheckDerivedCurve(string curve, string parameter)
    {
        var entity = ResolveEntity(curve, parameter);
        if (entity is SketchPoint)
            throw new LayerArgumentException($"'{curve}' is a point; a derived point is on a curve.", parameter);
    }

    private void CheckDerivedEnd(string point, string parameter)
    {
        LayerArgumentNullException.ThrowIfNull(point, parameter);
        if (!IsDerived(point))
            ResolvePoint(point, parameter);
    }

    private static void CheckDerivedFraction(double fraction)
    {
        if (!(fraction >= 0 && fraction <= 1))
            throw new LayerArgumentOutOfRangeException(nameof(fraction), fraction, "A fraction is from 0 to 1.");
    }
}

/// <summary>A derived point as a solution found it, or why it wasn't (decision 84007).</summary>
/// <param name="Global">Where it is in space; null where it wasn't found.</param>
/// <param name="Edge">The curve's edge, as <see cref="SketchSolution.Edges()"/> makes it.</param>
/// <param name="Fraction">The fraction of the edge's arc length it is at.</param>
/// <param name="Failure">Why it wasn't found; null where it was.</param>
internal sealed record DerivedValue(Point3D? Global, Edge? Edge, double Fraction, Diagnostic? Failure);

public sealed partial class SketchSolution
{
    /// <summary>The derived points, found on the solved geometry; empty where the sketch has none.</summary>
    internal ImmutableDictionary<string, DerivedValue> Derived { get; init; } = ImmutableDictionary<string, DerivedValue>.Empty;

    /// <summary>
    /// Each derived point of <paramref name="solved"/> on its solved curve, and a warning for each that can't be found: made
    /// only where the sketch has derived points, so a sketch without them solves as it did, bit for bit.
    /// </summary>
    internal static (ImmutableDictionary<string, DerivedValue> Values, ImmutableArray<Diagnostic> Warnings) FindDerived(ConstrainedSketch solved)
    {
        if (solved.DerivedPoints.IsEmpty)
            return (ImmutableDictionary<string, DerivedValue>.Empty, []);
        var values = ImmutableDictionary.CreateBuilder<string, DerivedValue>(StringComparer.Ordinal);
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        foreach (var d in solved.DerivedPoints)
        {
            var value = Find(solved, d, values);
            values[d.Id] = value;
            if (value.Failure is { } failure)
                warnings.Add(failure);
        }
        return (values.ToImmutable(), warnings.ToImmutable());
    }

    private static DerivedValue Find(ConstrainedSketch solved, SketchDerivedPoint d, IDictionary<string, DerivedValue> before)
    {
        DerivedValue Failed(string why, double? distance = null)
        {
            var warning = Diagnostic.Warning(SketchingDiagnostics.DerivedPointFailed, $"The derived point '{d.Id}' on '{d.Curve}' wasn't found: {why}.")
                .WithIds(d.Id, d.Curve);
            if (distance is { } far)
                warning = warning.WithValue("distance", far);
            return new DerivedValue(null, null, 0, warning);
        }

        var entity = solved.Entity(d.Curve);
        if (Solving.SketchSolver.IsDegenerate(entity, out string collapsed))
            return Failed($"the curve has collapsed ({collapsed})");
        var edge = MakeEdge(solved.Frame, entity);
        double fraction = d.Fraction;
        if (d.From is { } from && d.To is { } to)
        {
            double? a = FractionOn(from, out var whyA), b = a is null ? null : FractionOn(to, out whyA);
            if (a is null || b is null)
                return Failed(whyA!.Value.Why, whyA.Value.Distance);
            if (edge.IsClosed)
            {
                double span = b.Value - a.Value;
                span -= Math.Floor(span);
                fraction = a.Value + d.Fraction * span;
                if (fraction >= 1)
                    fraction -= 1;
            }
            else
                fraction = a.Value + d.Fraction * (b.Value - a.Value);
            fraction = Math.Clamp(fraction, 0, 1);
        }
        var at = ReferencePoints.Along(edge, fraction);
        if (!at.TryGetValue(out var point))
            return Failed(at.Error!.Message);
        return new DerivedValue(point, edge, fraction, null);

        double? FractionOn(string path, out (string Why, double? Distance)? why)
        {
            why = null;
            Point3D p;
            if (before.TryGetValue(path, out var earlier))
            {
                if (earlier.Global is not { } found)
                {
                    why = ($"the point '{path}' it is measured from wasn't found", null);
                    return null;
                }
                p = found;
            }
            else
                p = Global(solved.Frame, solved.Position(path));
            // On the curve within the modeling layer's tolerance, then its arc-length fraction as PositionAt takes it
            double distance = edge.DistanceTo(p);
            if (distance <= Constants.Tolerance)
            {
                try
                {
                    return edge.ParameterAtPoint(p);
                }
                catch (Exception e) when (e is ArgumentException or ModelingException)
                {
                    why = ($"the point '{path}' it is measured from couldn't be placed on the curve: {e.Message}", null);
                    return null;
                }
            }
            why = (string.Create(CultureInfo.InvariantCulture, $"the point '{path}' it is measured from isn't on the curve ({distance:G6} from it)"), distance);
            return null;
        }
    }

    /// <summary>
    /// A derived point's solved position (<see cref="ConstrainedSketch.PointAlong"/>,
    /// <see cref="ConstrainedSketch.PointBetween"/>), or the failure saying why it wasn't found, the solve's
    /// <see cref="SketchingDiagnostics.DerivedPointFailed"/> diagnostic, as an error: <see cref="Position"/> without the
    /// throw, for a caller asking during a drag, where a curve can collapse.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="id"/> isn't a derived point of the sketch (see
    /// <see cref="ConstrainedSketch.DerivedPoints"/>).</exception>
    public Result<Point2D> DerivedPosition(string id)
    {
        LayerArgumentNullException.ThrowIfNull(id);
        if (!Sketch.IsDerived(id))
            throw new LayerArgumentException($"'{id}' isn't a derived point of the sketch.", nameof(id));
        if (Derived.TryGetValue(id, out var value) && value.Global is { } point)
            return Local(Frame, point);
        var why = value?.Failure is { } failure
            ? Diagnostic.Error(failure.Code, failure.Message).WithIds(id)
            : Diagnostic.Error(SketchingDiagnostics.DerivedPointFailed, $"The derived point '{id}' wasn't found.").WithIds(id);
        if (value?.Failure is { } f && f.TryGetValue("distance", out double distance))
            why = why.WithValue("distance", distance);
        return Result<Point2D>.Failure(why);
    }

    /// <summary>The derived point's value, or null where <paramref name="id"/> is no derived point's.</summary>
    /// <exception cref="InvalidOperationException">It is a derived point that wasn't found (its warning says why).</exception>
    private Point3D? DerivedGlobal(string id)
    {
        if (!Sketch.IsDerived(id))
            return null;
        if (Derived.TryGetValue(id, out var value) && value.Global is { } point)
            return point;
        string why = value?.Failure?.Message ?? $"The derived point '{id}' wasn't found.";
        throw new InvalidOperationException(why);
    }
}
