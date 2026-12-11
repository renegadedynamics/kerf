// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Surfaces through curves (docs/api/construction.md): an n-sided filling, a plate surface bounded by edges and passing
/// through further curves and points, over OCCT's <c>BRepOffsetAPI_MakeFilling</c>.
/// </summary>
public static class Surfaces
{
    private static readonly Diagnostic Failure = Diagnostic.Error(ConstructionDiagnostics.FillFailed, "The filling couldn't be built.");

    /// <summary>
    /// The face filling <paramref name="boundaries"/>: the edges that bound it, in any order, each touching the face
    /// with its continuity (and, for G1 or G2, along its support face), and edges inside it that it passes through.
    /// </summary>
    /// <remarks>
    /// The history says which edge and vertex of the face each boundary edge and vertex generated. The face is measured
    /// against what was asked (decision 87001): a G1 or G2 edge whose face it meets more than
    /// <see cref="FillOptions.AngularTolerance"/> off fails, <see cref="ConstructionDiagnostics.FillNotTangent"/>, carrying
    /// the face; a bounding edge it strays from further than <see cref="FillOptions.Tolerance3D"/>, its tolerance raised to
    /// cover that, is the warning <see cref="ConstructionDiagnostics.FillInexact"/> with the figure. OCCT returned both as
    /// done.
    /// </remarks>
    /// <exception cref="ArgumentException">No bounding edge, a null edge, or a continuity other than C0, G1 and G2.</exception>
    public static Result<ShapeWithHistory<Face>> Fill(IReadOnlyList<FillConstraint> boundaries, FillOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(boundaries);
        options ??= FillOptions.Default;
        FillConstraint[] constraints = [.. boundaries];
        if (!constraints.Any(static b => b?.IsBoundary == true))
        {
            throw new KernelArgumentException("A filling needs at least one bounding edge.", nameof(boundaries));
        }
        var inputs = new List<Shape>(constraints.Length);
        foreach (FillConstraint boundary in constraints)
        {
            KernelArgumentNullException.ThrowIfNull(boundary, nameof(boundaries));
            MakerOutcome.NotNull(boundary.Edge, nameof(boundaries));
            if (boundary.Continuity is not (Continuity.C0 or Continuity.G1 or Continuity.G2))
            {
                throw new KernelArgumentException($"A filling's continuity is C0, G1 or G2, not {boundary.Continuity}.", nameof(boundaries));
            }
            inputs.Add(boundary.Edge);
            if (boundary.AdjacentFace is { IsDefault: false } support)
            {
                inputs.Add(support);
            }
        }
        Point3D[] points = options.Points.IsDefault ? [] : [.. options.Points];
        Result<ShapeWithHistory<Face>> result = EngineOperation.Run<Face>(range =>
        {
            var filling = new MakeFilling(options.Degree, options.SamplesPerCurve, options.Iterations, options.Anisotropic,
                                          options.Tolerance2D, options.Tolerance3D, options.AngularTolerance.Radians,
                                          options.CurvatureTolerance, options.MaxDegree, options.MaxSegments);
            if (options.InitialSurface is { IsDefault: false } initial)
            {
                filling.LoadInitSurface(initial);
            }
            foreach (FillConstraint boundary in constraints)
            {
                if (boundary.AdjacentFace is { IsDefault: false } support)
                {
                    filling.Add(boundary.Edge, support, boundary.Continuity, boundary.IsBoundary);
                }
                else
                {
                    filling.Add(boundary.Edge, boundary.Continuity, boundary.IsBoundary);
                }
            }
            foreach (Point3D point in points)
            {
                filling.Add(point);
            }
            return MakerOutcome.Of(filling, range, [.. inputs]);
        }, Failure, progress, cancellationToken, options.CheckResult ? "The filling's face" : null);
        return Measured(result, constraints, options);
    }

    // Kerf (decision 87001): OCCT's filling is done whatever its face misses by. Each bounding edge's face edge is measured
    // against the face (the largest distance at one parameter between its curve and the surface along its curve on the
    // face), and each tangency asked against its face (the largest angle between the normals along the edge). A tangency
    // missed past the angular tolerance fails, carrying the face: what was asked isn't what was made. A boundary further off
    // than the 3D tolerance is a warning with the figure, as the edges' tolerances were raised to cover it.
    private static Result<ShapeWithHistory<Face>> Measured(Result<ShapeWithHistory<Face>> result, FillConstraint[] constraints,
                                                           FillOptions options)
    {
        ShapeWithHistory<Face> built;
        if (!result.TryGetValue(out built!) && !result.TryGetInvalid(out built!))
        {
            return result;
        }
        Face face = built.Shape;
        double farthest = 0, steepest = 0;
        int farthestAt = -1, steepestAt = -1;
        for (int i = 0; i < constraints.Length; i++)
        {
            FillConstraint constraint = constraints[i];
            if (!constraint.IsBoundary || FaceEdgeOf(built, constraint.Edge) is not { } made)
            {
                continue;
            }
            double distance = BoundaryFit.Deviation(made, face);
            if (distance > farthest)
            {
                (farthest, farthestAt) = (distance, i);
            }
            if (constraint.Continuity != Continuity.C0 && constraint.AdjacentFace is { IsDefault: false } support)
            {
                Edge onSupport = Kerf.Engine.Construction.Filling.SurfaceFilling.EdgeOnSupport(constraint.Edge, support);
                double angle = BoundaryFit.NormalAngle(made, face, onSupport, support);
                if (angle > steepest)
                {
                    (steepest, steepestAt) = (angle, i);
                }
            }
        }
        if (steepestAt >= 0 && steepest > options.AngularTolerance.Radians)
        {
            FillConstraint missed = constraints[steepestAt];
            double degrees = steepest * 180 / Math.PI;
            Diagnostic error = Diagnostic.Error(ConstructionDiagnostics.FillNotTangent, string.Create(CultureInfo.InvariantCulture,
                    $"The filling isn't tangent to the face along edge {steepestAt + 1}: its surface is {degrees:G3}° off the face's, past the {options.AngularTolerance.Degrees:G3}° asked."))
                .WithValue("angle", degrees).WithValue("tolerance", options.AngularTolerance.Degrees).WithValue("edge", steepestAt + 1)
                .WithShapes(missed.Edge, missed.AdjacentFace!.Value);
            return Result<ShapeWithHistory<Face>>.Invalid(built, error, [.. result.Diagnostics.Where(d => !d.IsError)]);
        }
        if (farthestAt >= 0 && farthest > options.Tolerance3D)
        {
            result = result.WithWarning(Diagnostic.Warning(ConstructionDiagnostics.FillInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The filling strays {farthest:G3} from edge {farthestAt + 1}, past its 3D tolerance of {options.Tolerance3D:G3}: that edge's tolerance was raised to cover it."))
                .WithValue("largest", farthest).WithValue("tolerance", options.Tolerance3D).WithValue("edge", farthestAt + 1)
                .WithShapes(constraints[farthestAt].Edge));
        }
        return result;
    }

    // The face's edge a bounding edge generated, by the history
    private static Edge? FaceEdgeOf(ShapeWithHistory<Face> built, Edge edge)
    {
        foreach (Shape made in built.History.Generated(edge))
        {
            if (made.TryAs(out Edge madeEdge) && !Tool.Degenerated(madeEdge))
            {
                return madeEdge;
            }
        }
        return null;
    }
}

/// <summary>
/// How far an edge's curve on a face strays from its 3D curve, and the angle between two faces along an edge: the
/// measures <see cref="Surfaces.Fill"/> checks its face by (decision 87001).
/// </summary>
internal static class BoundaryFit
{
    // Samples along an edge: enough that the plate's error between the points it samples (15 a curve by default) is seen
    private const int Samples = 64;

    /// <summary>The largest distance, at one parameter, between <paramref name="edge"/>'s curve and <paramref name="face"/>'s
    /// surface along the edge's curve on it.</summary>
    public static double Deviation(Edge edge, Face face)
    {
        Curve3D? curve = Tool.Curve(edge, out double first, out double last);
        Curve2D? onFace = Tool.CurveOnSurface(edge, face, out double f2, out double l2);
        Surface? surface = Tool.Surface(face);
        if (curve is null || onFace is null || surface is null)
        {
            return 0;
        }
        double largest = 0;
        for (int i = 0; i <= Samples; i++)
        {
            double t = first + (last - first) * i / Samples;
            Point2D uv = onFace.Evaluate(Math.Clamp(t, Math.Min(f2, l2), Math.Max(f2, l2)));
            largest = Math.Max(largest, curve.Evaluate(t).DistanceTo(surface.Evaluate(uv.X, uv.Y)));
        }
        return largest;
    }

    /// <summary>
    /// The largest angle, in radians from 0 to π/2, between the normals of <paramref name="face"/> and <paramref name="support"/>
    /// along an edge, read at the same parameters on <paramref name="edge"/> (on the face) and <paramref name="onSupport"/>
    /// (on the support), which share a curve; points where either normal vanishes are passed over.
    /// </summary>
    public static double NormalAngle(Edge edge, Face face, Edge onSupport, Face support)
    {
        Curve2D? onFace = Tool.CurveOnSurface(edge, face, out double first, out double last);
        Curve2D? onOther = Tool.CurveOnSurface(onSupport, support, out double f2, out double l2);
        Surface? surface = Tool.Surface(face);
        Surface? other = Tool.Surface(support);
        if (onFace is null || onOther is null || surface is null || other is null)
        {
            return 0;
        }
        double largest = 0;
        for (int i = 0; i <= Samples; i++)
        {
            double t = first + (last - first) * i / Samples;
            if (Normal(surface, onFace.Evaluate(t)) is not { } a
                || Normal(other, onOther.Evaluate(Math.Clamp(t, Math.Min(f2, l2), Math.Max(f2, l2)))) is not { } b)
            {
                continue;
            }
            largest = Math.Max(largest, Math.Acos(Math.Min(1, Math.Abs(a.Dot(b)))));
        }
        return largest;
    }

    private static Vector3D? Normal(Surface surface, Point2D uv)
    {
        SurfaceDerivatives d = surface.Derivatives(uv.X, uv.Y, 1);
        Vector3D n = d.DerivativeU.Cross(d.DerivativeV);
        double length = n.Magnitude;
        return length > 1e-12 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude) ? n / length : null;
    }
}

/// <summary>
/// An edge a filling (<see cref="Surfaces.Fill"/>) bounds itself by or passes through, and how it meets it.
/// </summary>
/// <param name="Edge">The edge.</param>
/// <param name="Continuity">C0 (the face passes through the edge), G1 (and is tangent to <see cref="AdjacentFace"/> along it)
/// or G2 (and has its curvature).</param>
public sealed record FillConstraint(Edge Edge, Continuity Continuity = Continuity.C0)
{
    /// <summary>The face the filling is tangent to along the edge (G1, G2); the edge must lie on it.</summary>
    public Face? AdjacentFace { get; init; }

    /// <summary>True for an edge of the filling's boundary; false for a curve inside the face that it passes through.</summary>
    public bool IsBoundary { get; init; } = true;
}

/// <summary>How <see cref="Surfaces.Fill"/> builds its plate surface (OCCT's <c>BRepOffsetAPI_MakeFilling</c>; its defaults).</summary>
public sealed record FillOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults.</summary>
    public static FillOptions Default { get; } = new();

    /// <summary>Points the face passes through (an immutable array: the options don't keep a list the caller can change).</summary>
    public ImmutableArray<Point3D> Points { get; init; } = [];

    /// <summary>A face whose surface the plate starts from (OCCT's <c>LoadInitSurface</c>), or null to compute one.</summary>
    public Face? InitialSurface { get; init; }

    /// <summary>The degree of the plate's resolution.</summary>
    public int Degree { get; init; } = 3;

    /// <summary>The points taken on each constraint curve.</summary>
    public int SamplesPerCurve { get; init; } = 15;

    /// <summary>The iterations of the resolution.</summary>
    public int Iterations { get; init; } = 2;

    /// <summary>Allow an anisotropic resolution, for faces much longer than wide.</summary>
    public bool Anisotropic { get; init; }

    /// <summary>The 2D tolerance of the constraints.</summary>
    public double Tolerance2D { get; init; } = 0.00001;

    /// <summary>The 3D tolerance of the constraints.</summary>
    public double Tolerance3D { get; init; } = 0.0001;

    /// <summary>The angular tolerance of the G1 constraints; 0.01 radians (about 0.57°) by default.</summary>
    public Angle AngularTolerance { get; init; } = Angle.FromRadians(0.01);

    /// <summary>The curvature tolerance of the G2 constraints.</summary>
    public double CurvatureTolerance { get; init; } = 0.1;

    /// <summary>The highest degree of the approximated surface.</summary>
    public int MaxDegree { get; init; } = 8;

    /// <summary>The most segments of the approximated surface.</summary>
    public int MaxSegments { get; init; } = 9;
}
