// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Plate;
using Kerf.Engine.Foundation;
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
    /// The history says which edge and vertex of the face each boundary edge and vertex generated. A plate its boundary
    /// doesn't determine fails, <see cref="ConstructionDiagnostics.FillUndetermined"/>, carrying the face (decision
    /// 89002): where the boundary lies on or near a conic (at the default degree 3) or a line (degree 2), the plate's
    /// free polynomial is left to rounding, and the face fails where it leans on it by more than ten times
    /// <see cref="FillOptions.Tolerance3D"/>. OCCT returned it as done. A flat or symmetric loop, which doesn't pull the
    /// plate that way, fills. <see cref="FillOptions.Degree"/> 2, a tangency along an edge, or a point inside determines
    /// it.
    /// The plate's energy doesn't depend on how its parameter plane is turned, where OCCT's did (decision 89005). A plate
    /// singular to working precision whose regularised solution misses the boundary past the tolerance fails
    /// <see cref="ConstructionDiagnostics.FillIllConditioned"/> (decision 89006); at degree 3, a joint of C0 edges going on
    /// straight in the plate's parameters while the edges bend apart fails
    /// <see cref="ConstructionDiagnostics.FillSlopeKink"/> (decision 89007).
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
        PlateIndeterminacy indeterminacy = PlateIndeterminacy.None;
        double refusedResidual = 0;
        BuildPlateSurface.SlopeKink? kink = null;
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
            EngineOutcome outcome = MakerOutcome.Of(filling, range, [.. inputs]);
            if (filling.InternalFilling().InternalBuilder() is { } builder)
            {
                if (filling.IsDone)
                {
                    indeterminacy = builder.Indeterminacy(AllowedSpread * options.Tolerance3D);
                }
                refusedResidual = builder.RefusedResidual;
                kink = builder.Kink;
            }
            return outcome;
        }, Failure, progress, cancellationToken, options.CheckResult ? "The filling's face" : null);
        if (result.IsFailure && kink is { } k)
        {
            return Result<ShapeWithHistory<Face>>.Failure(Diagnostic.Error(ConstructionDiagnostics.FillSlopeKink, string.Create(CultureInfo.InvariantCulture,
                    $"The filling's boundary goes on straight in the plate's parameters at {k.At} (turning {k.Turn * 180 / Math.PI:G3} degrees) while its edges bend by {k.Bend * 180 / Math.PI:G3} degrees there: a degree-{options.Degree} plate is smooth across that joint, and no surface of finite bending energy meets both sides within the 3D tolerance. Fill it at degree 2, give the edges a tangency, give an initial surface on which the joint turns, or make the joint smooth."))
                .WithValue("bend", k.Bend).WithValue("turn", k.Turn).WithValue("spacing", k.Spacing).WithValue("tolerance", options.Tolerance3D));
        }
        if (result.IsFailure && refusedResidual > 0)
        {
            return Result<ShapeWithHistory<Face>>.Failure(Diagnostic.Error(ConstructionDiagnostics.FillIllConditioned, string.Create(CultureInfo.InvariantCulture,
                    $"The filling's plate couldn't be solved to tolerance: its equations are singular to working precision, and the regularised solution misses a constraint by {refusedResidual:G3}, past the 3D tolerance {options.Tolerance3D:G3}. The boundary's points are nearly collinear in the plate's parameters, or repeat."))
                .WithValue("residual", refusedResidual).WithValue("tolerance", options.Tolerance3D));
        }
        return Determined(result, indeterminacy, options);
    }

    /// <summary>
    /// How many times the 3D tolerance a direction's spread may reach before it counts as unsettled, and the face may
    /// owe to the unsettled ones, before <see cref="Fill"/> fails (decision 89002).
    /// </summary>
    internal const double AllowedSpread = 10;

    // Kerf (decision 89002): OCCT returns the plate whatever its free polynomial is left to rounding. Where the face leans
    // on a direction its constraints don't settle (one that moves it more than AllowedSpread times the 3D tolerance while
    // every constraint stays within tolerance) by more than that much across itself, the face is a guess: fail, carrying
    // it. A face the data don't pull along such a direction (a flat loop, a symmetric one) is kept.
    private static Result<ShapeWithHistory<Face>> Determined(Result<ShapeWithHistory<Face>> result,
                                                             PlateIndeterminacy indeterminacy, FillOptions options)
    {
        double allowed = AllowedSpread * options.Tolerance3D;
        if (!result.TryGetValue(out ShapeWithHistory<Face>? built))
        {
            return result;
        }
        if (!double.IsFinite(indeterminacy.Realized))
        {
            // the measure couldn't be computed (review 1): the fill isn't failed on it, and says so
            Diagnostic unmeasured = Diagnostic.Warning(ConstructionDiagnostics.FillUnmeasured,
                "The filling's plate couldn't be measured for how well its boundary determines it, so it isn't checked for it.");
            return Result<ShapeWithHistory<Face>>.Success(built, [.. result.Diagnostics, unmeasured]);
        }
        if (!(indeterminacy.Realized > allowed))
        {
            return result;
        }
        Diagnostic error = Diagnostic.Error(ConstructionDiagnostics.FillUndetermined, string.Create(CultureInfo.InvariantCulture,
                $"The filling's surface isn't determined by its boundary: it lies {indeterminacy.Realized:G3} across itself along a shape its constraints leave free (another surface as smooth, meeting every constraint within tolerance, lies {(double.IsFinite(indeterminacy.Spread) ? indeterminacy.Spread.ToString("G3", CultureInfo.InvariantCulture) : "any distance")} from it), past the {allowed:G3} allowed ({AllowedSpread:G3} times the 3D tolerance). The boundary lies on or near a curve that leaves the plate's free polynomial undetermined (a conic at degree 3, a line at degree 2); a point inside, a tangency along an edge, or splitting the boundary determines it."))
            .WithValue("realized", indeterminacy.Realized).WithValue("tolerance", options.Tolerance3D).WithValue("allowed", allowed);
        if (double.IsFinite(indeterminacy.Spread))
        {
            error = error.WithValue("spread", indeterminacy.Spread); // never a non-finite value in a diagnostic
        }
        return Result<ShapeWithHistory<Face>>.Invalid(built, error, [.. result.Diagnostics.Where(d => !d.IsError)]);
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

    /// <summary>
    /// The degree of the plate's resolution: 3 by default. A plate of degree d leaves polynomials of degree d - 1 to its
    /// constraints, so degree 3 is undetermined by a boundary on or near a conic, and degree 2 only by a straight one
    /// (decision 89002).
    /// </summary>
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
