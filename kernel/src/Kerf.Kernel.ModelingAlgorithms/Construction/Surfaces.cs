// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Plate;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using CoonsFilling = Kerf.Engine.Construction.Surfaces.BSplineCurves;
using FillingStyle = Kerf.Engine.Construction.Surfaces.FillingStyle;

namespace Kerf.Construction;

/// <summary>
/// Surfaces through curves (docs/api/construction.md): an n-sided filling, a plate surface bounded by edges and passing
/// through further curves and points, over OCCT's <c>BRepOffsetAPI_MakeFilling</c>; and the Coons patch of two, three or
/// four sides, over OCCT's <c>GeomFill_BSplineCurves</c>.
/// </summary>
public static partial class Surfaces
{
    private static readonly Diagnostic Failure = Diagnostic.Error(ConstructionDiagnostics.FillFailed, "The filling couldn't be built.");

    /// <summary>
    /// The face filling <paramref name="boundaries"/>: the edges that bound it, in any order, each touching the face
    /// with its continuity (and, for G1 or G2, along its support face), and edges inside it that it passes through.
    /// </summary>
    /// <remarks>
    /// The history says which edge and vertex of the face each boundary edge and vertex generated. The face is measured
    /// against what was asked (decision 3311): a G1 or G2 edge whose face it meets more than
    /// <see cref="FillOptions.AngularTolerance"/> off fails, <see cref="ConstructionDiagnostics.FillNotTangent"/>, carrying
    /// the face; a bounding edge it strays from further than <see cref="FillOptions.Tolerance3D"/>, its tolerance raised to
    /// cover that, is the warning <see cref="ConstructionDiagnostics.FillInexact"/> with the figure. OCCT returned both as
    /// done. Any error the engine gave (an invalid face) is kept beside the tangency's.
    /// <para>
    /// A plate its boundary doesn't determine fails, <see cref="ConstructionDiagnostics.FillUndetermined"/>, carrying the
    /// face (decision 3330): where the boundary lies on or near a conic (at the default degree 3) or a line (degree 2), the
    /// plate's free polynomial is left to rounding, and the face fails where it leans on it by more than ten times
    /// <see cref="FillOptions.Tolerance3D"/>. OCCT returned it as done. A flat or symmetric loop, which doesn't pull the
    /// plate that way, fills. <see cref="FillOptions.Degree"/> 2, a tangency along an edge, or a point inside determines
    /// it. Across a lobed loop the plate dips or rises past the loop's heights by its nature (decision 3315; Kerf.Modeling's
    /// <c>Patch</c> chooses the degree and checks the result).
    /// The plate's energy doesn't depend on how its parameter plane is turned, where OCCT's did (decision 3333). A plate
    /// singular to working precision whose regularised solution misses the boundary past the tolerance fails
    /// <see cref="ConstructionDiagnostics.FillIllConditioned"/> (decision 3334); at degree 3, a joint of C0 edges going on
    /// straight in the plate's parameters while the edges bend apart fails
    /// <see cref="ConstructionDiagnostics.FillSlopeKink"/> (decision 3335).
    /// </para>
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
        result = Determined(result, indeterminacy, options);
        // The measuring projects curves, which can fit past their tolerance: an expected failure, the result's error
        return InexactFits.Watched(() => Measured(result, constraints, options));
    }

    /// <summary>
    /// How many times the 3D tolerance a direction's spread may reach before it counts as unsettled, and the face may
    /// owe to the unsettled ones, before <see cref="Fill"/> fails (decision 3330).
    /// </summary>
    internal const double AllowedSpread = 10;

    // Kerf (decision 3330): OCCT returns the plate whatever its free polynomial is left to rounding. Where the face leans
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

    // Kerf (decision 3311): OCCT's filling is done whatever its face misses by. Each bounding edge's face edge is measured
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
            // Any error the engine reported (an invalid face) is kept beside it: both are said
            return Result<ShapeWithHistory<Face>>.Invalid(built, [error, .. result.Diagnostics]);
        }
        if (farthestAt >= 0 && farthest > options.Tolerance3D)
        {
            result = result.WithWarning(Diagnostic.Warning(ConstructionDiagnostics.FillInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The filling strays {farthest:G3} from edge {farthestAt + 1}, past its 3D tolerance of {options.Tolerance3D:G3}: that edge's tolerance was raised to cover it."))
                .WithValue("deviation", farthest).WithValue("tolerance", options.Tolerance3D).WithValue("edge", farthestAt + 1)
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

    /// <summary>
    /// The Coons patch bounded by two, three or four sides: a B-spline face whose bounding edges are the sides' curves
    /// exactly, the bilinearly blended Coons patch of their control points (OCCT's <c>GeomFill_BSplineCurves</c> in the
    /// Stretch style), so it lies in the sides' plane where they are planar.
    /// </summary>
    /// <param name="sides">The sides in order round the loop, each running either way; consecutive sides (and the last and
    /// the first) meet end to end within 1e-7. Three sides: the patch's fourth side collapses to the corner where the last
    /// and the first meet, a degenerate edge; two sides: the ruled surface between them, both its other sides collapsed.</param>
    /// <param name="checkResult">Check the face, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid.</param>
    /// <param name="progress">The progress to report.</param>
    /// <param name="cancellationToken">Stops the operation.</param>
    /// <returns>
    /// The face, its history saying which of its edges and vertices each side and corner generated; or
    /// <c>construction.fill-failed</c> for sides that don't meet (values <c>gap</c> and <c>corner</c>, from 1) or a patch
    /// that can't be made. The face's edges are B-splines: a circular side is its exact rational form. Nothing checks
    /// whether the patch folds over itself (a bowtie's does): that is the caller's to check (Kerf.Modeling's <c>Patch</c>
    /// does). Decision 3312.
    /// </returns>
    /// <exception cref="ArgumentException">Fewer than two or more than four sides, a null side, or a degenerate one.</exception>
    public static Result<ShapeWithHistory<Face>> Coons(IReadOnlyList<Edge> sides, bool checkResult = true, IProgress<double>? progress = null,
                                                       CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(sides);
        Edge[] given = [.. sides];
        if (given.Length is < 2 or > 4)
        {
            throw new KernelArgumentException($"A Coons patch has two, three or four sides, not {given.Length}.", nameof(sides));
        }
        foreach (Edge side in given)
        {
            MakerOutcome.NotNull(side, nameof(sides));
            if (Tool.Degenerated(side))
            {
                throw new KernelArgumentException("A Coons patch's side can't be a degenerate edge.", nameof(sides));
            }
        }
        return EngineOperation.Run<Face>(range => CoonsOutcome(given), CoonsFailure, progress, cancellationToken,
                                         checkResult ? "The Coons patch's face" : null);
    }

    private static readonly Diagnostic CoonsFailure = Diagnostic.Error(ConstructionDiagnostics.FillFailed, "The Coons patch couldn't be built.");

    // The meeting of sides within which GeomFill_BSplineCurves arranges them (Precision::Confusion)
    private const double CornerGap = 1e-7;

    private static EngineOutcome CoonsOutcome(Edge[] sides)
    {
        var curves = new BSplineCurve3D[sides.Length];
        for (int i = 0; i < sides.Length; i++)
        {
            Curve3D? curve = Tool.Curve(sides[i], out double first, out double last);
            if (curve is null)
            {
                return new EngineOutcome(false, static () => default, Failure: Diagnostic.Error(ConstructionDiagnostics.FillFailed,
                    string.Create(CultureInfo.InvariantCulture, $"The Coons patch's side {i + 1} has no curve.")));
            }
            Result<BSplineCurve3D> converted = new TrimmedCurve3D(curve, first, last).ToBSpline();
            if (!converted.TryGetValue(out BSplineCurve3D? bspline))
            {
                return new EngineOutcome(false, static () => default, Failure: converted.Error);
            }
            curves[i] = bspline;
        }
        // Each corner: an end of a side within the gap of an end of the next
        for (int i = 0; i < curves.Length; i++)
        {
            BSplineCurve3D a = curves[i], b = curves[(i + 1) % curves.Length];
            double gap = new[] { a.StartPoint.DistanceTo(b.StartPoint), a.StartPoint.DistanceTo(b.EndPoint),
                                 a.EndPoint.DistanceTo(b.StartPoint), a.EndPoint.DistanceTo(b.EndPoint) }.Min();
            if (!(gap <= CornerGap))
            {
                return new EngineOutcome(false, static () => default, Failure: Diagnostic.Error(ConstructionDiagnostics.FillFailed,
                        string.Create(CultureInfo.InvariantCulture, $"The Coons patch's sides {i + 1} and {(i + 1) % curves.Length + 1} don't meet: they are {gap:G3} apart, more than {CornerGap:G1}."))
                    .WithValue("gap", gap).WithValue("corner", i + 1));
            }
        }
        var filling = new CoonsFilling();
        if (curves.Length == 4)
        {
            filling.Init(curves[0], curves[1], curves[2], curves[3], FillingStyle.StretchStyle);
        }
        else if (curves.Length == 3)
        {
            // The corner where the last side meets the first collapses: a side of two poles there
            Point3D corner = Near(curves[0].StartPoint, curves[2]) ? curves[0].StartPoint : curves[0].EndPoint;
            var point = new BSplineCurve3D([corner, corner], [0.0, 1.0], [2, 2], 1);
            filling.Init(curves[0], curves[1], curves[2], point, FillingStyle.StretchStyle);
        }
        else
        {
            // The ruled surface between the two, the second turned to start where the first does
            BSplineCurve3D second = curves[1].StartPoint.DistanceTo(curves[0].StartPoint) <= CornerGap
                ? curves[1] : (BSplineCurve3D)curves[1].Reversed();
            filling.Init(curves[0], second, FillingStyle.StretchStyle);
        }
        BSplineSurface surface = filling.Surface()!;
        Result<Face> made = ShapeFactory.FromSurface(surface, checkResult: false);
        if (!made.TryGetValue(out Face face))
        {
            return new EngineOutcome(false, static () => default, Failure: made.Error);
        }
        // The history: each side generated the face's edge along it, each corner the face's vertex there
        var history = new History();
        List<Edge> faceEdges = [.. face.SubShapes<Edge>().Where(e => !Tool.Degenerated(e))];
        foreach (Edge side in sides)
        {
            Edge along = faceEdges.MinBy(e => FarthestOf(side, e));
            history.AddGenerated(side, along);
            foreach (Vertex vertex in side.SubShapes<Vertex>())
            {
                Point3D p = Tool.Pnt(vertex);
                Vertex at = face.SubShapes<Vertex>().MinBy(v => Tool.Pnt(v).DistanceTo(p));
                history.AddGenerated(vertex, at);
            }
        }
        return new EngineOutcome(true, () => face, history);

        static bool Near(Point3D p, BSplineCurve3D curve) =>
            Math.Min(p.DistanceTo(curve.StartPoint), p.DistanceTo(curve.EndPoint)) <= CornerGap;
    }

    /// <summary>
    /// The Gordon surface through a network of curves (OCCT's <c>GeomFill_Gordon</c>): a B-spline surface through every
    /// profile and every guide, each profile crossing each guide. The engine converts the curves to B-splines, finds where
    /// each profile meets each guide (within <paramref name="tolerance"/>), orders and orients the network, reparametrizes
    /// the curves to shared parameters and interpolates them exactly; a closed family gives a surface closed that way.
    /// Polynomial curves give a polynomial surface at their degree (decision 3526: native OCCT gives a rational one of
    /// three times the degree, the same surface with about nine times the poles); a rational curve in either family gives a
    /// rational surface of up to three times the curves' degree. Where curves cross the others at different fractions of
    /// their lengths, native OCCT's surface has a crease between them at each inner crossing: past 0.003 degrees this one is
    /// smooth instead, just as exactly through its curves, at twice the degree (decision 84101), unless it would take over
    /// four times the poles, bend much more sharply or fold, or a family is closed: then it is OCCT's, creased. Any crease
    /// past 0.003 degrees left between the curves, those where arcs of 150 degrees or more join among them, is the warning
    /// <see cref="ConstructionDiagnostics.GordonCreased"/>, with the reason.
    /// </summary>
    /// <remarks>
    /// Nothing here checks what a caller would want checked (decision 3529): where a profile meets a guide twice the
    /// engine takes one of the two, quietly; curves that miss each other by up to <paramref name="tolerance"/> are taken
    /// to meet; and the surface may ripple or fold between the curves. Kerf.Modeling's <c>NetworkSurface</c> checks all of
    /// that. What is checked here is the surface against its curves: each curve is measured against the surface's iso
    /// line where it lies, on every knot span of the curve and of the surface, with every peak refined
    /// (<see cref="GordonSurface.Deviation"/>, sampled, so the largest found: a narrow feature between samples could
    /// be missed). An exact surface farther from its curves than <paramref name="tolerance"/> is refused
    /// (<see cref="ConstructionDiagnostics.GordonFailed"/>, <c>approximate</c> 1), or with
    /// <paramref name="allowApproximate"/> returned as approximate (decision 3521). Curves of mixed weights (polynomial
    /// profiles with rational guides, or arcs of different spans) are built exactly: one family is lifted to weights that
    /// agree with the other's (decision 3520), which raises the surface's degree. The surface is frozen.
    /// </remarks>
    /// <param name="profiles">The profiles, at least two: each lies on the surface along u, at a v of its own.</param>
    /// <param name="guides">The guides, at least two: each lies on the surface along v, at a u of its own.</param>
    /// <param name="tolerance">The distance within which a profile and a guide are taken to meet, positive and finite.</param>
    /// <param name="allowApproximate">Where the exact construction fails (mixed rational curves past the highest degree),
    /// fit an approximate surface instead of failing; <see cref="GordonSurface.IsApproximate"/> says so.</param>
    /// <returns>The surface and where the curves lie on it, or <see cref="ConstructionDiagnostics.GordonFailed"/>.
    /// A crease left between the curves is a warning, <see cref="ConstructionDiagnostics.GordonCreased"/>.</returns>
    /// <exception cref="ArgumentException">Fewer than two profiles or guides, a null curve, or a tolerance that isn't
    /// positive and finite.</exception>
    public static Result<GordonSurface> Gordon(IReadOnlyList<Curve3D> profiles, IReadOnlyList<Curve3D> guides, double tolerance,
                                               bool allowApproximate = false)
    {
        KernelArgumentNullException.ThrowIfNull(profiles);
        KernelArgumentNullException.ThrowIfNull(guides);
        if (profiles.Count < 2 || guides.Count < 2)
        {
            throw new KernelArgumentException($"A Gordon surface needs at least two profiles and two guides, not {profiles.Count} and {guides.Count}.", nameof(profiles));
        }
        if (!(tolerance > 0) || !double.IsFinite(tolerance))
        {
            throw new KernelArgumentException($"A Gordon surface's tolerance must be positive and finite, not {tolerance}.", nameof(tolerance));
        }
        var profileArray = new Engine.NCollection_Array1<Curve3D>(1, profiles.Count);
        var guideArray = new Engine.NCollection_Array1<Curve3D>(1, guides.Count);
        for (int i = 0; i < profiles.Count; i++)
        {
            KernelArgumentNullException.ThrowIfNull(profiles[i], nameof(profiles));
            profileArray.ChangeAt(i) = profiles[i];
        }
        for (int i = 0; i < guides.Count; i++)
        {
            KernelArgumentNullException.ThrowIfNull(guides[i], nameof(guides));
            guideArray.ChangeAt(i) = guides[i];
        }
        // Watched (decision 2797): a curve that isn't a B-spline is converted to one, and a conversion kept past its
        // tolerance (an offset curve's, say) is the result's warning, not an exception out of a member that returns a result
        return InexactFits.Watched(() => GordonOf(profileArray, guideArray, tolerance, allowApproximate));
    }

    private static Result<GordonSurface> GordonOf(Engine.NCollection_Array1<Curve3D> profileArray, Engine.NCollection_Array1<Curve3D> guideArray,
                                                  double tolerance, bool allowApproximate)
    {
        try
        {
            var gordon = new Engine.Construction.Surfaces.Gordon
            {
                Law = Engine.Construction.Surfaces.GordonSmoothing.Asked.Value ?? Engine.Construction.Surfaces.GordonLaw.Quadratic,
                MeasuresCreases = true,
                IsProvedUnfolded = surface => Folds(surface, surface.Bounds, Cancellation.Current).TryGetValue(out var proof) && proof.Outcome == SurfaceFoldOutcome.Proved,
            };
            gordon.Init(profileArray, guideArray, tolerance);
            gordon.SetApproximationMode(allowApproximate ? Engine.Construction.Surfaces.Gordon.ApproximationMode.AllowApproximateFallback
                                                         : Engine.Construction.Surfaces.Gordon.ApproximationMode.ExactOnly);
            gordon.Perform();
            var report = gordon.Report();
            if (!gordon.IsDone)
            {
                bool approximable = report.Status is Engine.Construction.Surfaces.Gordon.ResultStatus.CurveCompatibilityFailed
                    or Engine.Construction.Surfaces.Gordon.ResultStatus.SkinningFailed or Engine.Construction.Surfaces.Gordon.ResultStatus.ReferenceSurfaceFailed
                    or Engine.Construction.Surfaces.Gordon.ResultStatus.KnotAlignmentFailed or Engine.Construction.Surfaces.Gordon.ResultStatus.RationalDegreeOverflow
                    or Engine.Construction.Surfaces.Gordon.ResultStatus.RationalConstructionFailed or Engine.Construction.Surfaces.Gordon.ResultStatus.ConstructionFailed
                    or Engine.Construction.Surfaces.Gordon.ResultStatus.RationalReparametrizationFailed
                    or Engine.Construction.Surfaces.Gordon.ResultStatus.ExactDeviationExceeded;
                return Result<GordonSurface>.Failure(Diagnostic.Error(ConstructionDiagnostics.GordonFailed,
                        string.Create(CultureInfo.InvariantCulture, $"The Gordon surface couldn't be built: {report.Status} at {report.FailedStage}."))
                    .WithValue("stage", (int)report.FailedStage).WithValue("status", (int)report.Status)
                    .WithValue("approximate", !allowApproximate && approximable ? 1 : 0));
            }
            var made = Said(gordon.Surface(), report, gordon.ProfileParameters(), gordon.GuideParameters(), gordon.Left, null);
            // Not kept failing where the caller's cancellation stopped the measure of its crease
            return gordon.Replaced is not { } replaced ? made
                : Result<GordonSurface>.Success(made.Value with { Replaced = new Lazy<Result<GordonSurface>>(() =>
                {
                    var was = replaced();
                    return Said(was.Surface, was.Report, was.ProfileParameters, was.GuideParameters, was.Left, "the smooth surface made in its place failed a check of the caller's");
                }, LazyThreadSafetyMode.PublicationOnly) }, made.Diagnostics);
        }
        catch (Exception caught) when (Engine.Foundation.Refusal.IsFailure(caught))
        {
            return Result<GordonSurface>.Failure(Diagnostic.Error(ConstructionDiagnostics.GordonFailed,
                $"The Gordon surface couldn't be built: {caught.Message}").WithValue("stage", 0).WithValue("status", 0).WithValue("approximate", 0));
        }
    }

    // The surface made, with its deviation and the warning of the crease left in it; `instead` why, where the reason can't say
    private static Result<GordonSurface> Said(BSplineSurface surface, Engine.Construction.Surfaces.Gordon.BuildReport report, IReadOnlyList<double> profileParameters,
                                              IReadOnlyList<double> guideParameters,
                                              (Engine.Construction.Surfaces.GordonCreaseReason Reason, Engine.Construction.Surfaces.GordonCrease Crease)? crease, string? instead)
    {
        // The surface from its prepared curves, plus the prepared curves from those given where they were rebuilt
        double deviation = Math.Max(Math.Max(report.MaxProfileDeviation, report.MaxGuideDeviation), report.MaxApproximationDeviation)
                           + report.MaxReparametrizationDeviation;
        // Measured (decision 3483): every knot span of the curve and of the surface along it, every peak refined; raised
        // by its rounding, of the surface's poles' magnitude (decision 3515)
        var poles = surface.ControlPoints;
        double scale = 0;
        for (int i = 0; i < poles.RowCount; i++)
            for (int j = 0; j < poles.ColumnCount; j++)
                scale = Math.Max(scale, Math.Max(Math.Abs(poles[i, j].X), Math.Max(Math.Abs(poles[i, j].Y), Math.Abs(poles[i, j].Z))));
        var made = new GordonSurface(surface, report.IsApproximate, report.MaxContactGap,
                                 [.. profileParameters], [.. guideParameters], Figure.Measured(deviation, scale));
        if (crease is not { } left)
            return made;
        string why = left.Reason switch
        {
            Engine.Construction.Surfaces.GordonCreaseReason.TooLarge => "the smooth surface that would take its place would take over four times its poles",
            Engine.Construction.Surfaces.GordonCreaseReason.Fairer => "the smooth surface that would take its place bends much more sharply than it, or folds",
            Engine.Construction.Surfaces.GordonCreaseReason.Unbuilt => instead ?? "the smooth surface that would take its place couldn't be made",
            Engine.Construction.Surfaces.GordonCreaseReason.Pieces => "curves made in pieces, as arcs of 150 degrees or more are, join there",
            Engine.Construction.Surfaces.GordonCreaseReason.Corner => "a curve given turns a corner on the same line, and the surface turns there by more than the corner does",
            _ => "the surface is closed, and a closed one isn't smoothed",
        };
        double degrees = left.Crease.Angle * 180 / Math.PI;
        var at = left.Crease.Point;
        return Result<GordonSurface>.Success(made, [Diagnostic.Warning(ConstructionDiagnostics.GordonCreased, string.Create(CultureInfo.InvariantCulture,
                $"The Gordon surface has a crease of {degrees:G3} degrees between its curves, at its largest near ({at.X:G6}, {at.Y:G6}, {at.Z:G6}): {why}. An offset of it will be refused."))
            .WithValue("reason", (int)left.Reason).WithValue("angle", degrees).WithValue(left.Crease.IsConstantU ? "u" : "v", left.Crease.Line)
            .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z)]);
    }

    // The farthest of a side's midpoint and ends from an edge's curve (which of the face's edges runs along the side)
    private static double FarthestOf(Edge side, Edge edge)
    {
        Curve3D curve = Tool.Curve(side, out double first, out double last)!;
        Curve3D other = Tool.Curve(edge, out double f, out double l)!;
        double farthest = 0;
        foreach (double t in (ReadOnlySpan<double>)[first, (first + last) / 2, last])
        {
            Point3D p = curve.Evaluate(t);
            double nearest = Math.Min(p.DistanceTo(other.Evaluate(f)), p.DistanceTo(other.Evaluate(l)));
            foreach (CurvePoint foot in other.Project(p))
            {
                if (foot.Parameter >= f - Tolerances.Parametric && foot.Parameter <= l + Tolerances.Parametric)
                {
                    nearest = Math.Min(nearest, foot.Distance);
                }
            }
            farthest = Math.Max(farthest, nearest);
        }
        return farthest;
    }
}

/// <summary>A Gordon surface (<see cref="Surfaces.Gordon"/>) and where its curves lie on it.</summary>
/// <param name="Surface">The surface, frozen: profiles along u, guides along v.</param>
/// <param name="IsApproximate">Whether it was fitted rather than built exactly (the approximate fallback, or an approximate
/// reparametrization of a rational curve), or built exactly but measured farther from its curves than the tolerance
/// (decision 3521), so it passes through the curves only within <see cref="Deviation"/>.</param>
/// <param name="ContactGap">The largest gap at which a profile and a guide were taken to meet.</param>
/// <param name="ProfileParameters">The v of each profile on the surface, in the network's order (sorted, not the order given).</param>
/// <param name="GuideParameters">The u of each guide on the surface, in the network's order.</param>
/// <param name="Deviation">The largest distance found between a curve and the surface's iso line where it lies, at the same
/// parameter (decision 3521): the curves as the engine prepared them (reparametrized to the shared parameters), each
/// sampled on every knot span of its own and of the surface's, several points a span, every peak refined. Sampled, so
/// the largest found, not a proved bound: <see cref="FigureBasis.Measured"/> (decision 3483).</param>
public sealed record GordonSurface(BSplineSurface Surface, bool IsApproximate, double ContactGap,
                                   ImmutableArray<double> ProfileParameters, ImmutableArray<double> GuideParameters,
                                   Figure Deviation)
{
    internal Lazy<Result<GordonSurface>>? Replaced { get; init; }

    /// <summary>
    /// Where this surface was made smooth in the place of one creased between its curves (decision 84101), the creased one,
    /// as native OCCT makes it, with its warning (<see cref="ConstructionDiagnostics.GordonCreased"/>, reason 3); else null.
    /// It is made already, only its crease measured when first asked for: for a caller with checks of its own that the smooth
    /// one fails (decision 84110). Provisional in 0.14: it may change.
    /// </summary>
    public Result<GordonSurface>? Creased() => Replaced?.Value;
}

/// <summary>
/// How far an edge's curve on a face strays from its 3D curve, and the angle between two faces along an edge: the
/// measures <see cref="Surfaces.Fill"/> checks its face by (decision 3311).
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

    /// <summary>
    /// The degree of the plate's resolution: 3 by default. A plate of degree d leaves polynomials of degree d - 1 to its
    /// constraints, so degree 3 is undetermined by a boundary on or near a conic, and degree 2 only by a straight one
    /// (decision 3330).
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
