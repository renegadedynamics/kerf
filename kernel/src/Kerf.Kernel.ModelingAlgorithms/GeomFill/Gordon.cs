// Port of: src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_Gordon.hxx
// Port of: src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_Gordon.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2025-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using static Kerf.Geometry.ParametrizationKind;
using static Kerf.Geometry.Continuity;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>
/// A Gordon surface (transfinite interpolation) through a network of intersecting profile and guide curves: the
/// curves are converted to B-splines, periodic ones expanded, their contacts found, the network ordered and the
/// curves reparametrised to shared parameters, then <see cref="NetworkSurface"/> builds the surface. It
/// generalises GeomFill_Coons (four boundaries) to N x M networks.
/// </summary>
/// <remarks>
/// A working object (decision 21). <see cref="Init"/> converts the caller's curves into B-splines of its own
/// (GeomConvert copies) and <see cref="Perform"/> works on further copies, so the caller's curves are never changed;
/// <see cref="Surface"/> hands out the surface frozen. <see cref="SetParallelMode"/> runs the contact search in
/// parallel; the result is the serial one (decision 490).
/// </remarks>
internal class Gordon
{
    /// <summary>Result state of the last Perform() call.</summary>
    public enum ResultStatus
    {
        NotStarted,
        Done,
        InvalidInput,
        ConversionFailed,
        IntersectionFailed,
        OrderingFailed,
        ReparametrizationFailed,
        CompatibilityFailed,
        CurveCompatibilityFailed,
        RationalReparametrizationFailed,
        SkinningFailed,
        ReferenceSurfaceFailed,
        KnotAlignmentFailed,
        RationalDegreeOverflow,
        RationalConstructionFailed,
        PeriodicityFailed,
        ApproximationFailed,
        ConstructionFailed,
        // Kerf: the exact construction, measured, is farther from its curves than the tolerance (decision 3521)
        ExactDeviationExceeded
    }

    /// <summary>Controls behavior when exact pole-based construction fails.</summary>
    public enum ApproximationMode
    {
        ExactOnly,
        AllowApproximateFallback
    }

    /// <summary>Construction stage reached by the last Perform() call.</summary>
    public enum BuildStage
    {
        NotStarted,
        InputConversion,
        ContactDiscovery,
        NetworkOrdering,
        Reparametrization,
        ExactConstruction,
        Validation,
        Approximation
    }

    /// <summary>Diagnostics for the last Perform() call.</summary>
    public struct BuildReport : IEquatable<BuildReport>
    {
        public ResultStatus Status = ResultStatus.NotStarted;
        public BuildStage FailedStage = BuildStage.NotStarted;
        public bool IsApproximate = false;
        public double MaxContactGap = 0.0;
        public double MaxReparametrizationDeviation = 0.0;
        public double MaxProfileDeviation = 0.0;
        public double MaxGuideDeviation = 0.0;
        public double MaxApproximationDeviation = 0.0;

        public BuildReport()
        {
        }

        public readonly bool Equals(BuildReport other) =>
            Status == other.Status && FailedStage == other.FailedStage && IsApproximate == other.IsApproximate
            && MaxContactGap.Equals(other.MaxContactGap)
            && MaxReparametrizationDeviation.Equals(other.MaxReparametrizationDeviation)
            && MaxProfileDeviation.Equals(other.MaxProfileDeviation) && MaxGuideDeviation.Equals(other.MaxGuideDeviation)
            && MaxApproximationDeviation.Equals(other.MaxApproximationDeviation);

        public override readonly bool Equals(object? obj) => obj is BuildReport other && Equals(other);

        public override readonly int GetHashCode() =>
            HashCode.Combine(Status, FailedStage, IsApproximate, MaxContactGap, MaxReparametrizationDeviation,
                             MaxProfileDeviation, MaxGuideDeviation, MaxApproximationDeviation);

        public static bool operator ==(BuildReport left, BuildReport right) => left.Equals(right);

        public static bool operator !=(BuildReport left, BuildReport right) => !left.Equals(right);
    }

    private NCollection_Array1<BSplineCurve3D?> _inputProfiles = new();
    private NCollection_Array1<BSplineCurve3D?> _inputGuides = new();
    private NCollection_Array1<BSplineCurve3D?> _profiles = new();
    private NCollection_Array1<BSplineCurve3D?> _guides = new();
    private NCollection_Array2<double> _profileParams = new();
    private NCollection_Array2<double> _guideParams = new();
    private BSplineSurface? _surface;
    private double _tolerance = 0.0;
    private bool _isUClosed = false;
    private bool _isVClosed = false;
    private bool _toUseParallel = false;
    private ApproximationMode _approximationMode = ApproximationMode.ExactOnly;
    private BuildReport _report = new();
    // Kerf: where each prepared profile and guide lies on the surface (its v and u), in the network's order, for a caller
    // that measures the surface against its curves itself (Surfaces.Gordon). Empty until Perform succeeds
    private double[] _profileSurfaceParams = [];
    private double[] _guideSurfaceParams = [];

    // Kerf: the network as found, ordered and turned one way, before its curves are brought to shared parameters: the smooth
    // build starts from it, as finding the crossings is most of the first build's time. Null where that wasn't reached
    private sealed record Prepared(NCollection_Array1<BSplineCurve3D?> Profiles, NCollection_Array1<BSplineCurve3D?> Guides,
                                   NCollection_Array2<double> ProfileParams, NCollection_Array2<double> GuideParams,
                                   bool IsUClosed, bool IsVClosed, double MaxContactGap);
    private Prepared? _prepared;

    private static NCollection_Array2<double> CopyOf(NCollection_Array2<double> from, int profiles, int guides)
    {
        var to = new NCollection_Array2<double>(1, profiles, 1, guides);
        for (int i = 0; i < profiles; ++i)
        {
            for (int k = 0; k < guides; ++k)
            {
                to.ChangeAt(i, k) = from.At(i, k);
            }
        }
        return to;
    }

    // Returns whether at least one prepared curve uses rational weights.
    private static bool HasRationalCurve(NCollection_Array1<BSplineCurve3D?> curves)
    {
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            if (curves.At(curveIdx) is not null && curves.At(curveIdx)!.IsRational)
            {
                return true;
            }
        }
        return false;
    }

    // Returns whether either prepared curve family uses rational weights.
    private static bool HasRationalCurve(NCollection_Array1<BSplineCurve3D?> profiles,
                                         NCollection_Array1<BSplineCurve3D?> guides)
    {
        return HasRationalCurve(profiles) || HasRationalCurve(guides);
    }

    // Converts detailed network-construction statuses to the public Gordon status.
    private static ResultStatus MapNetworkStatus(NetworkSurface.ResultStatus status)
    {
        switch (status)
        {
            case NetworkSurface.ResultStatus.Done:
                return ResultStatus.Done;
            case NetworkSurface.ResultStatus.InvalidInput:
                return ResultStatus.CompatibilityFailed;
            case NetworkSurface.ResultStatus.CurveCompatibilityFailed:
                return ResultStatus.CurveCompatibilityFailed;
            case NetworkSurface.ResultStatus.SkinningFailed:
                return ResultStatus.SkinningFailed;
            case NetworkSurface.ResultStatus.ReferenceSurfaceFailed:
                return ResultStatus.ReferenceSurfaceFailed;
            case NetworkSurface.ResultStatus.KnotAlignmentFailed:
                return ResultStatus.KnotAlignmentFailed;
            case NetworkSurface.ResultStatus.RationalDegreeOverflow:
                return ResultStatus.RationalDegreeOverflow;
            case NetworkSurface.ResultStatus.RationalConstructionFailed:
                return ResultStatus.RationalConstructionFailed;
            case NetworkSurface.ResultStatus.PeriodicityFailed:
                return ResultStatus.PeriodicityFailed;
            case NetworkSurface.ResultStatus.NotStarted:
            case NetworkSurface.ResultStatus.ConstructionFailed:
                return ResultStatus.ConstructionFailed;
        }
        return ResultStatus.ConstructionFailed;
    }

    // Returns true when a sampled fallback can still use a validated prepared network.
    private static bool CanApproximateAfterExactFailure(ResultStatus status)
    {
        return status == ResultStatus.CurveCompatibilityFailed || status == ResultStatus.SkinningFailed
               || status == ResultStatus.ReferenceSurfaceFailed || status == ResultStatus.KnotAlignmentFailed
               || status == ResultStatus.RationalDegreeOverflow
               || status == ResultStatus.RationalConstructionFailed
               || status == ResultStatus.ConstructionFailed;
    }

    // Chooses a deterministic fallback grid density from the prepared network itself.
    private static int FallbackSampleCount(NCollection_Array1<BSplineCurve3D?> curves)
    {
        int nbSamples = Max(curves.Size(), 2);
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            if (curves.At(curveIdx) is not null)
            {
                nbSamples = Max(nbSamples, curves.At(curveIdx)!.ControlPointCount);
            }
        }
        return Max(nbSamples, BSplineCurve3D.MaxDegree / 2);
    }

    // Returns regularly spaced parameters in the unit interval.
    private static NCollection_Array1<double> UnitParameters(int nbSamples)
    {
        NCollection_Array1<double> parameters = new(1, nbSamples);
        for (int sampleIdx = 0; sampleIdx < nbSamples; ++sampleIdx)
        {
            parameters.ChangeAt(sampleIdx) = (double)sampleIdx / (double)(nbSamples - 1);
        }
        return parameters;
    }

    // Fits a non-exact B-spline surface through a point grid for approximate fallback.
    private static BSplineSurface? ApproximateGrid(NCollection_Array2<Point3D> points, double tolerance)
    {
        PointsToBSplineSurface approx = new();
        approx.Init(points, IsoParametric, 1, BSplineSurface.MaxDegree, C1,
                      Max(tolerance, global::Kerf.Engine.Foundation.Precision.Confusion()));
        return approx.IsDone ? approx.Surface() : null;
    }

    // Samples the prepared profiles as section curves of an approximate profile skin.
    private static NCollection_Array2<Point3D> ProfileSampleGrid(NCollection_Array1<BSplineCurve3D?> profiles,
                                                                int nbUSamples)
    {
        NCollection_Array1<double> uParams = UnitParameters(nbUSamples);
        NCollection_Array2<Point3D> points = new(1, nbUSamples, 1, profiles.Size());
        for (int profileIdx = 0; profileIdx < profiles.Size(); ++profileIdx)
        {
            CurveGrid evaluator = new(profiles.At(profileIdx));
            // Kerf (decision 2681): never an empty grid read as points; a B-spline always evaluates, so this is a guard
            NCollection_Array1<Point3D> profilePoints = GridEvaluated.Checked(evaluator.EvaluateGrid(uParams), uParams.Size());
            for (int uIdx = 0; uIdx < nbUSamples; ++uIdx)
            {
                points.ChangeAt(uIdx, profileIdx) = profilePoints.At(uIdx);
            }
        }
        return points;
    }

    // Samples the prepared guides as section curves of an approximate guide skin.
    private static NCollection_Array2<Point3D> GuideSampleGrid(NCollection_Array1<BSplineCurve3D?> guides,
                                                              int nbVSamples)
    {
        NCollection_Array1<double> vParams = UnitParameters(nbVSamples);
        NCollection_Array2<Point3D> points = new(1, guides.Size(), 1, nbVSamples);
        for (int guideIdx = 0; guideIdx < guides.Size(); ++guideIdx)
        {
            CurveGrid evaluator = new(guides.At(guideIdx));
            NCollection_Array1<Point3D> guidePoints = GridEvaluated.Checked(evaluator.EvaluateGrid(vParams), vParams.Size());
            for (int vIdx = 0; vIdx < nbVSamples; ++vIdx)
            {
                points.ChangeAt(guideIdx, vIdx) = guidePoints.At(vIdx);
            }
        }
        return points;
    }

    // Builds a sampled fallback from approximate profile, guide, and reference surfaces.
    private static BSplineSurface? ApproximatePreparedNetwork(NCollection_Array1<BSplineCurve3D?> profiles,
                                                                   NCollection_Array1<BSplineCurve3D?> guides,
                                                                   NCollection_Array2<Point3D> intersections,
                                                                   double tolerance)
    {
        int nbUSamples = FallbackSampleCount(profiles);
        int nbVSamples = FallbackSampleCount(guides);

        BSplineSurface? profileSurface = ApproximateGrid(ProfileSampleGrid(profiles, nbUSamples), tolerance);
        BSplineSurface? guideSurface = ApproximateGrid(GuideSampleGrid(guides, nbVSamples), tolerance);
        BSplineSurface? referenceSurface = ApproximateGrid(intersections, tolerance);
        if (profileSurface is null || guideSurface is null || referenceSurface is null)
        {
            return null;
        }
        NCollection_Array2<Point3D> points = new(1, nbUSamples, 1, nbVSamples);
        NCollection_Array1<double> uParams = UnitParameters(nbUSamples);
        NCollection_Array1<double> vParams = UnitParameters(nbVSamples);
        SurfaceGrid profileEvaluator = new(profileSurface);
        SurfaceGrid guideEvaluator = new(guideSurface);
        SurfaceGrid referenceEvaluator = new(referenceSurface);
        // Kerf (decision 2681): never an empty grid read as points, as in the sample grids above
        NCollection_Array2<Point3D> profilePoints = GridEvaluated.Checked(profileEvaluator.EvaluateGrid(uParams, vParams));
        NCollection_Array2<Point3D> guidePoints = GridEvaluated.Checked(guideEvaluator.EvaluateGrid(uParams, vParams));
        NCollection_Array2<Point3D> referencePoints = GridEvaluated.Checked(referenceEvaluator.EvaluateGrid(uParams, vParams));
        for (int uIdx = 0; uIdx < nbUSamples; ++uIdx)
        {
            for (int vIdx = 0; vIdx < nbVSamples; ++vIdx)
            {
                Xyz point = profilePoints.At(uIdx, vIdx).XYZ() + guidePoints.At(uIdx, vIdx).XYZ()
                                - referencePoints.At(uIdx, vIdx).XYZ();
                points.ChangeAt(uIdx, vIdx) = new Point3D(point);
            }
        }
        return ApproximateGrid(points, tolerance);
    }

    // Resets all report fields before starting a construction attempt.
    private static void ResetReport(ref BuildReport report)
    {
        report = new BuildReport();
    }

    // Records the result status and its failing construction stage.
    private static void SetStatus(ref BuildReport report, ResultStatus newStatus, BuildStage stage)
    {
        report.Status = newStatus;
        report.FailedStage = newStatus == ResultStatus.Done ? BuildStage.NotStarted : stage;
    }

    // Returns whether every profile closes geometrically at its parameter endpoints.
    private static bool AreClosedCurves(NCollection_Array1<BSplineCurve3D?> curves, double tolerance)
    {
        if (curves.IsEmpty())
        {
            return false;
        }
        double aTolerance = Max(tolerance, global::Kerf.Engine.Foundation.Precision.Confusion());
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            BSplineCurve3D? curve = curves.At(curveIdx);
            if (curve is null
                || curve.Value(curve.FirstParameter).DistanceTo(curve.Value(curve.LastParameter)) > aTolerance)
            {
                return false;
            }
        }
        return true;
    }

    // Clones input curves because network preparation modifies its working copies.
    private static bool CopyWorkingCurves(NCollection_Array1<BSplineCurve3D?> input,
                                          NCollection_Array1<BSplineCurve3D?> working)
    {
        try
        {
            for (int curveIdx = 0; curveIdx < input.Size(); ++curveIdx)
            {
                if (input.At(curveIdx) is null)
                {
                    return false;
                }
                working.ChangeAt(curveIdx) = input.At(curveIdx)!.Copy() as BSplineCurve3D;
                if (working.At(curveIdx) is null)
                {
                    return false;
                }
            }
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return false;
        }
        return true;
    }

    // Returns the first knot in the requested surface parameter direction.
    private static double SurfaceStartParameter(BSplineSurface surface, bool isU)
    {
        return isU ? surface.UKnot(1) : surface.VKnot(1);
    }

    // Returns the last knot in the requested surface parameter direction.
    private static double SurfaceEndParameter(BSplineSurface surface, bool isU)
    {
        return isU ? surface.UKnot(surface.UKnotCount) : surface.VKnot(surface.VKnotCount);
    }

    // Maps a unit parameter to the knot range of the requested surface direction.
    private static double SurfaceParameter(BSplineSurface surface, bool isU, double unitParameter)
    {
        double first = SurfaceStartParameter(surface, isU);
        return first + unitParameter * (SurfaceEndParameter(surface, isU) - first);
    }

    // Measures the maximum deviation of a curve from its corresponding surface isoparameter.
    // Kerf: sampled on every knot span of the curve and of the surface along it, several points a span, and every
    // local peak refined (decision 3521); OCCT sampled the curve's spans only, unrefined. fixedParameter is the
    // surface's own parameter (mapped once, by the caller).
    private static double MaxCurveDeviation(BSplineSurface surface, BSplineCurve3D curve,
                                            double fixedParameter, bool isProfile)
    {
        CurveAdaptor adaptor = new(curve);
        double curveFirst = curve.FirstParameter;
        double curveLast = curve.LastParameter;
        double deviation(double parameter)
        {
            double unit = (parameter - curveFirst) / (curveLast - curveFirst);
            double u = isProfile ? SurfaceParameter(surface, true, unit) : fixedParameter;
            double v = isProfile ? fixedParameter : SurfaceParameter(surface, false, unit);
            return adaptor.EvalD0(parameter).DistanceTo(surface.Value(u, v));
        }

        List<double> breaks = new(curve.KnotCount + (isProfile ? surface.UKnotCount : surface.VKnotCount));
        for (int knotIdx = 1; knotIdx <= curve.KnotCount; ++knotIdx)
        {
            breaks.Add(curve.Knot(knotIdx));
        }
        double surfaceFirst = SurfaceStartParameter(surface, isProfile);
        double surfaceLast = SurfaceEndParameter(surface, isProfile);
        int surfaceKnots = isProfile ? surface.UKnotCount : surface.VKnotCount;
        for (int knotIdx = 1; knotIdx <= surfaceKnots; ++knotIdx)
        {
            double knot = isProfile ? surface.UKnot(knotIdx) : surface.VKnot(knotIdx);
            double parameter = curveFirst + (knot - surfaceFirst) / (surfaceLast - surfaceFirst) * (curveLast - curveFirst);
            breaks.Add(Math.Clamp(parameter, curveFirst, curveLast));
        }
        return global::Kerf.Engine.Construction.Surfaces.GordonUtilities.MaxOnSpans(
            deviation, breaks, Max(8, curve.Degree + (isProfile ? surface.UDegree : surface.VDegree) + 2));
    }

    // Returns the largest profile-to-surface deviation over all profile isoparameters.
    private static double MaxProfileDeviation(BSplineSurface surface,
                                              NCollection_Array1<BSplineCurve3D?> profiles,
                                              math_Vector profileParams)
    {
        double maxDeviation = 0.0;
        for (int profileIdx = 0; profileIdx < profiles.Size(); ++profileIdx)
        {
            double v = SurfaceParameter(surface, false, profileParams[profileIdx + 1]);
            maxDeviation = Max(maxDeviation, MaxCurveDeviation(surface, profiles.At(profileIdx)!, v, true));
        }
        return maxDeviation;
    }

    // Returns the largest guide-to-surface deviation over all guide isoparameters.
    private static double MaxGuideDeviation(BSplineSurface surface,
                                            NCollection_Array1<BSplineCurve3D?> guides,
                                            math_Vector guideParams)
    {
        double maxDeviation = 0.0;
        for (int guideIdx = 0; guideIdx < guides.Size(); ++guideIdx)
        {
            double u = SurfaceParameter(surface, true, guideParams[guideIdx + 1]);
            maxDeviation = Max(maxDeviation, MaxCurveDeviation(surface, guides.At(guideIdx)!, u, false));
        }
        return maxDeviation;
    }

    /// <summary>
    /// Kerf (decision 84101): the law that brings curves crossing at parameters of their own to shared ones: OCCT's,
    /// linear between crossings, by default, which creases the surface at each; or a smooth one, for a surface OCCT's
    /// creases, where it takes no more poles than <see cref="GordonSmoothing.MostTimesLinear"/> allows.
    /// </summary>
    public GordonLaw Law { get; set; } = GordonLaw.Linear;

    /// <summary>Which surface was made, and why (decision 84101).</summary>
    public GordonForm Form { get; private set; }

    /// <summary>
    /// The proof that a surface neither folds nor crosses itself, asked of the smooth surface before it is kept: every
    /// caller that needs a sheet holds it to that, and where the creased surface has the proof and the smooth one hasn't,
    /// the network would be refused for being smoothed. Given by the caller, as the proof is a later area's.
    /// </summary>
    public Func<BSplineSurface, bool>? IsProvedUnfolded { get; init; }

    /// <summary>Whether <see cref="Perform"/> measures the crease it leaves (<see cref="Left"/>).</summary>
    public bool MeasuresCreases { get; init; }

    /// <summary>The largest crease of <see cref="GordonSmoothing.LeastCrease"/> or more that was left, but for the corners of
    /// the curves given, and why (decision 84103); null where there is none.</summary>
    public (GordonCreaseReason Reason, GordonCrease Crease)? Left { get; private set; }

    /// <summary>The surface as made, and what was measured of it.</summary>
    internal sealed record Outcome(BSplineSurface Surface, BuildReport Report, IReadOnlyList<double> ProfileParameters, IReadOnlyList<double> GuideParameters,
                                   (GordonCreaseReason Reason, GordonCrease Crease)? Left);

    /// <summary>
    /// Where a smooth surface was kept, the creased one it took the place of (decision 84110): for a caller with checks of its
    /// own that the smooth one fails. Its crease is measured only when it is asked for. Null where none was replaced.
    /// </summary>
    public Func<Outcome>? Replaced { get; private set; }

    /// <summary>Performs the Gordon surface construction.</summary>
    public void Perform()
    {
        (Form, Left, Replaced) = (GordonForm.Plain, null, null);
        long mostPoles = 0;
        _prepared = null;
        Build(GordonLaw.Linear, mostPoles, out _);
        if ((Law == GordonLaw.Linear && !MeasuresCreases) || !IsDone || _surface is null)
        {
            return;
        }
        // Closed, the law would have to join up at the seam too, so it is left as it is
        bool isClosed = _surface.IsUPeriodic || _surface.IsVPeriodic, isTried = Law != GordonLaw.Linear && !isClosed && !_report.IsApproximate;
        double least = GordonSmoothing.AskedLeast.Value ?? GordonSmoothing.LeastCrease;
        var (free, beside) = Creases(!isTried, least);
        // A line where a curve given turns a corner keeps its crease, smooth law or not: smoothed only for the other lines
        if (!isTried || !(free?.Angle > least))
        {
            Leave(isClosed ? GordonCreaseReason.Closed : GordonCreaseReason.Unbuilt, free, beside);
            return;
        }
        // Kerf: creased, so made again by the smooth law; where that can't be had in the poles, fails, comes out past the
        // tolerance or is much less fair, the one already made is kept (each build makes its own arrays, so nothing of it has changed)
        var made = (_surface, _report, _profiles, _guides, _profileParams, _guideParams, _isUClosed, _isVClosed, _profileSurfaceParams, _guideSurfaceParams);
        mostPoles = GordonSmoothing.AskedAnyway.Value ? GordonSmoothing.MostPoles
            : Math.Min(GordonSmoothing.MostPoles, GordonSmoothing.MostTimesLinear(Law) * _surface.UControlPointCount * _surface.VControlPointCount);
        try
        {
            Build(Law, mostPoles, out GordonForm form);
            Form = form != GordonForm.Smooth ? form
                : !IsDone || _report.IsApproximate || _surface is null ? GordonForm.CreasedUnbuilt
                : (long)_surface.UControlPointCount * _surface.VControlPointCount > mostPoles ? GordonForm.CreasedTooLarge
                : !GordonSmoothing.AskedAnyway.Value && !(GordonFairness.Of(_surface, made._surface!, _guideSurfaceParams, _profileSurfaceParams).IsFair && (IsProvedUnfolded is null || IsProvedUnfolded(_surface))) ? GordonForm.CreasedFairer
                : GordonForm.Smooth;
        }
        catch (Exception caught) when (global::Kerf.Engine.Foundation.Refusal.IsFailure(caught))
        {
            // Whatever the smooth build threw, the creased surface is made already
            Form = GordonForm.CreasedUnbuilt;
        }
        if (Form != GordonForm.Smooth)
        {
            (_surface, _report, _profiles, _guides, _profileParams, _guideParams, _isUClosed, _isVClosed, _profileSurfaceParams, _guideSurfaceParams) = made;
        }
        else
        {
            Replaced = () =>
            {
                made._surface!.Freeze();
                var (free, beside) = Creases(made._surface, made._profiles, made._profileSurfaceParams, made._guides, made._guideSurfaceParams, true, GordonSmoothing.LeastCrease);
                return new Outcome(made._surface, made._report, made._profileSurfaceParams, made._guideSurfaceParams, Larger(GordonCreaseReason.Unbuilt, free, beside));
            };
        }
        if (MeasuresCreases)
        {
            (free, beside) = Creases(true, GordonSmoothing.LeastCrease);
            Leave(Form switch
            {
                GordonForm.CreasedTooLarge => GordonCreaseReason.TooLarge,
                GordonForm.CreasedFairer => GordonCreaseReason.Fairer,
                GordonForm.CreasedUnbuilt => GordonCreaseReason.Unbuilt,
                // Smooth, or no curve needed a law: what is left on a line without a corner is no curve's speed
                _ => GordonCreaseReason.Pieces,
            }, free, beside);
        }
    }

    // The creases of the surface as it stands
    private (GordonCrease? Free, GordonCrease? Beside) Creases(bool isFull, double limit) =>
        Creases(_surface!, _profiles, _profileSurfaceParams, _guides, _guideSurfaceParams, isFull, limit);

    private static (GordonCrease? Free, GordonCrease? Beside) Creases(BSplineSurface surface, NCollection_Array1<BSplineCurve3D?> profiles, double[] profileV,
                                                                     NCollection_Array1<BSplineCurve3D?> guides, double[] guideU, bool isFull, double limit) =>
        GordonCreases.Of(surface, [.. Enumerable.Range(0, profiles.Length()).Select(i => profiles.At(i)!)], profileV,
                         [.. Enumerable.Range(0, guides.Length()).Select(i => guides.At(i)!)], guideU, limit, isFull);

    // Says the larger crease was left, if either is worth saying, and why
    private void Leave(GordonCreaseReason reason, GordonCrease? free, GordonCrease? beside) => Left = Larger(reason, free, beside);

    private static (GordonCreaseReason Reason, GordonCrease Crease)? Larger(GordonCreaseReason reason, GordonCrease? free, GordonCrease? beside)
    {
        double most = Math.Max(free?.Angle ?? 0, beside?.Angle ?? 0);
        if (!(most > GordonSmoothing.LeastCrease))
        {
            return null;
        }
        return free is { } f && f.Angle == most ? (reason, f) : (GordonCreaseReason.Corner, beside!.Value);
    }

    private void Build(GordonLaw law, long mostPoles, out GordonForm form)
    {
        form = GordonForm.CreasedUnbuilt;
        ResetReport(ref _report);
        _surface = null;
        _isUClosed = false;
        _isVClosed = false;
        _profileSurfaceParams = [];
        _guideSurfaceParams = [];

        if (_inputProfiles.Size() < 2 || _inputGuides.Size() < 2)
        {
            SetStatus(ref _report, ResultStatus.InvalidInput, BuildStage.InputConversion);
            return;
        }

        bool isPrepared = law != GordonLaw.Linear && _prepared is not null;
        int profileCount = _inputProfiles.Length(), guideCount = _inputGuides.Length();
        _profiles = new NCollection_Array1<BSplineCurve3D?>(1, profileCount);
        _guides = new NCollection_Array1<BSplineCurve3D?>(1, guideCount);
        if (!CopyWorkingCurves(isPrepared ? _prepared!.Profiles : _inputProfiles, _profiles)
            || !CopyWorkingCurves(isPrepared ? _prepared!.Guides : _inputGuides, _guides))
        {
            SetStatus(ref _report, ResultStatus.ConversionFailed, BuildStage.InputConversion);
            return;
        }

        _profileParams = isPrepared ? CopyOf(_prepared!.ProfileParams, profileCount, guideCount) : new NCollection_Array2<double>(1, profileCount, 1, guideCount);
        _guideParams = isPrepared ? CopyOf(_prepared!.GuideParams, profileCount, guideCount) : new NCollection_Array2<double>(1, profileCount, 1, guideCount);

        global::Kerf.Engine.Construction.Surfaces.GordonUtilities.NetworkPreparation network = new(_profiles, _guides, _profileParams, _guideParams,
                                                          _tolerance, _toUseParallel);

        if (isPrepared)
        {
            (_isUClosed, _isVClosed, _report.MaxContactGap) = (_prepared!.IsUClosed, _prepared.IsVClosed, _prepared.MaxContactGap);
        }
        else
        {
            if (!network.ConvertCurvesToUnitInterval())
            {
                SetStatus(ref _report, ResultStatus.ConversionFailed, BuildStage.InputConversion);
                return;
            }

            // Kerf: a caller's time limit (Cancellation) is observed between the stages
            Cancellation.ThrowIfRequested();
            if (!network.FillIntersectionParameters())
            {
                SetStatus(ref _report, ResultStatus.IntersectionFailed, BuildStage.ContactDiscovery);
                return;
            }
            _report.MaxContactGap = network.MaxContactGap();

            // Kerf: a caller's time limit (Cancellation) is observed between the stages
            Cancellation.ThrowIfRequested();
            if (!network.ReorderNetwork())
            {
                SetStatus(ref _report, ResultStatus.OrderingFailed, BuildStage.NetworkOrdering);
                return;
            }
            if (!network.NormalizeIntersectionParameters(ref _isUClosed, ref _isVClosed))
            {
                SetStatus(ref _report, ResultStatus.CompatibilityFailed, BuildStage.NetworkOrdering);
                return;
            }
            _isUClosed = _isUClosed || AreClosedCurves(_profiles, _tolerance);
            var profiles = new NCollection_Array1<BSplineCurve3D?>(1, profileCount);
            var guides = new NCollection_Array1<BSplineCurve3D?>(1, guideCount);
            if (Law != GordonLaw.Linear && CopyWorkingCurves(_profiles, profiles) && CopyWorkingCurves(_guides, guides))
            {
                _prepared = new Prepared(profiles, guides, CopyOf(_profileParams, profileCount, guideCount), CopyOf(_guideParams, profileCount, guideCount),
                                         _isUClosed, _isVClosed, _report.MaxContactGap);
            }
        }
        bool hasApproximateReparametrization = false;
        // Kerf: a caller's time limit (Cancellation) is observed between the stages
        Cancellation.ThrowIfRequested();
        form = law == GordonLaw.Linear ? GordonForm.Plain : network.EqualizeSmoothly(law, mostPoles);
        if (law != GordonLaw.Linear && form != GordonForm.Smooth)
        {
            return;
        }
        if (form != GordonForm.Smooth && !network.EqualizeIntersectionParameters(_approximationMode == ApproximationMode.AllowApproximateFallback,
                                                     ref hasApproximateReparametrization))
        {
            SetStatus(ref _report,
                      HasRationalCurve(_profiles, _guides) ? ResultStatus.RationalReparametrizationFailed
                                                             : ResultStatus.ReparametrizationFailed,
                      BuildStage.Reparametrization);
            return;
        }
        _report.MaxReparametrizationDeviation = network.MaxReparametrizationDeviation();

        if (!network.NormalizeIntersectionParameters(ref _isUClosed, ref _isVClosed))
        {
            SetStatus(ref _report, ResultStatus.CompatibilityFailed, BuildStage.Reparametrization);
            return;
        }
        _isUClosed = _isUClosed || AreClosedCurves(_profiles, _tolerance);

        Matrix profileParamMatrix = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.ToMatrix(_profileParams);
        Matrix guideParamMatrix = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.ToMatrix(_guideParams);

        math_Vector guideParamValues = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.ColumnMeans(profileParamMatrix);
        math_Vector profileParamValues = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.RowMeans(guideParamMatrix);

        // Kerf: a caller's time limit (Cancellation) is observed between the stages
        Cancellation.ThrowIfRequested();
        NetworkSurface networkSurface = new();
        networkSurface.Init(_profiles, _guides, profileParamValues.Array1(), guideParamValues.Array1(),
                             network.IntersectionPoints(), network.IntersectionWeights(), _tolerance, _isUClosed,
                             _isVClosed);
        networkSurface.Perform();

        if (!networkSurface.IsDone)
        {
            ResultStatus exactStatus = MapNetworkStatus(networkSurface.Status());
            if (_approximationMode == ApproximationMode.AllowApproximateFallback
                && CanApproximateAfterExactFailure(exactStatus))
            {
                _surface = ApproximatePreparedNetwork(_profiles, _guides, network.IntersectionPoints(), _tolerance);
                if (_surface is not null)
                {
                    _report.IsApproximate = true;
                    KeepSurfaceParameters(profileParamValues, guideParamValues);
                    _report.MaxApproximationDeviation =
                      Max(MaxProfileDeviation(_surface, _profiles, profileParamValues),
                          MaxGuideDeviation(_surface, _guides, guideParamValues));
                    SetStatus(ref _report, ResultStatus.Done, BuildStage.Approximation);
                    return;
                }
                SetStatus(ref _report, ResultStatus.ApproximationFailed, BuildStage.Approximation);
                return;
            }
            SetStatus(ref _report, exactStatus, BuildStage.ExactConstruction);
            return;
        }

        _surface = networkSurface.Surface();
        Cancellation.ThrowIfRequested();
        KeepSurfaceParameters(profileParamValues, guideParamValues);
        _report.MaxProfileDeviation = MaxProfileDeviation(_surface, _profiles, profileParamValues);
        _report.MaxGuideDeviation = MaxGuideDeviation(_surface, _guides, guideParamValues);
        // Kerf: an exact construction measured farther from its curves than the tolerance isn't exact: refused, or
        // where an approximation is allowed, kept and said to be approximate (decision 3521). The curves it was built
        // through are the prepared ones; where one was rebuilt to take the shared parameters, its own distance from
        // the curve given adds (the two figures' sum estimates the distance to the curve given at each parameter)
        double measuredDeviation = Max(_report.MaxProfileDeviation, _report.MaxGuideDeviation)
                                   + _report.MaxReparametrizationDeviation;
        if (!hasApproximateReparametrization && !(measuredDeviation <= _tolerance))
        {
            if (_approximationMode != ApproximationMode.AllowApproximateFallback)
            {
                _surface = null;
                _profileSurfaceParams = [];
                _guideSurfaceParams = [];
                SetStatus(ref _report, ResultStatus.ExactDeviationExceeded, BuildStage.Validation);
                return;
            }
            hasApproximateReparametrization = true;
        }
        _report.IsApproximate = hasApproximateReparametrization;
        _report.MaxApproximationDeviation =
          _report.IsApproximate ? Max(_report.MaxProfileDeviation, _report.MaxGuideDeviation) : 0.0;
        SetStatus(ref _report, ResultStatus.Done, BuildStage.Validation);
    }

    // Kerf: the surface parameters of the profiles (v) and guides (u), kept for ProfileParameters and GuideParameters
    private void KeepSurfaceParameters(math_Vector profileParams, math_Vector guideParams)
    {
        _profileSurfaceParams = new double[profileParams.Length()];
        for (int i = 0; i < _profileSurfaceParams.Length; i++)
        {
            _profileSurfaceParams[i] = SurfaceParameter(_surface!, false, profileParams[profileParams.Lower() + i]);
        }
        _guideSurfaceParams = new double[guideParams.Length()];
        for (int i = 0; i < _guideSurfaceParams.Length; i++)
        {
            _guideSurfaceParams[i] = SurfaceParameter(_surface!, true, guideParams[guideParams.Lower() + i]);
        }
    }

    /// <summary>Kerf: the v of each profile on the surface, in the network's order (after Perform succeeded).</summary>
    public IReadOnlyList<double> ProfileParameters() => _profileSurfaceParams;

    /// <summary>Kerf: the u of each guide on the surface, in the network's order (after Perform succeeded).</summary>
    public IReadOnlyList<double> GuideParameters() => _guideSurfaceParams;

    /// <summary>Creates an empty Gordon surface algorithm.</summary>
    public Gordon()
    {
    }

    /// <summary>
    /// Initializes the algorithm with profile curves (V-direction sections, at least two), guide curves
    /// (U-direction sections, at least two) and the geometric tolerance of intersection detection. The curves are
    /// converted to B-splines of the algorithm's own; the caller's are not changed.
    /// </summary>
    public void Init(NCollection_Array1<Curve3D> profiles, NCollection_Array1<Curve3D> guides,
                     double tolerance)
    {
        _tolerance = tolerance;
        _isUClosed = false;
        _isVClosed = false;
        ResetReport(ref _report);
        _surface = null;

        int nbProf = profiles.Size();
        int nbGuid = guides.Size();

        if (nbProf < 2 || nbGuid < 2)
        {
            // Store counts but don't try to convert - Perform() will check and return.
            _inputProfiles = new NCollection_Array1<BSplineCurve3D?>(1, nbProf);
            _inputGuides = new NCollection_Array1<BSplineCurve3D?>(1, nbGuid);
            return;
        }

        // Convert input arrays to immutable B-spline seeds. Perform() deep-copies these
        // seeds before applying destructive preparation steps.
        _inputProfiles = new NCollection_Array1<BSplineCurve3D?>(1, nbProf);
        _inputGuides = new NCollection_Array1<BSplineCurve3D?>(1, nbGuid);

        for (int profileIdx = 0; profileIdx < nbProf; ++profileIdx)
        {
            _inputProfiles.ChangeAt(profileIdx) = global::Kerf.Engine.Geometry.Conversion.GeomConvert.CurveToBSplineCurve(profiles.At(profileIdx));
        }
        for (int guideIdx = 0; guideIdx < nbGuid; ++guideIdx)
        {
            _inputGuides.ChangeAt(guideIdx) = global::Kerf.Engine.Geometry.Conversion.GeomConvert.CurveToBSplineCurve(guides.At(guideIdx));
        }

        // Initialize parameter matrices.
        _profileParams = new NCollection_Array2<double>(1, nbProf, 1, nbGuid);
        _guideParams = new NCollection_Array2<double>(1, nbProf, 1, nbGuid);
    }

    /// <summary>Enables/disables parallel processing in internal stages (single-thread by default).</summary>
    public void SetParallelMode(bool toUseParallel) => _toUseParallel = toUseParallel;

    /// <summary>Sets optional fallback behavior for failures in exact B-spline construction.</summary>
    public void SetApproximationMode(ApproximationMode mode) => _approximationMode = mode;

    /// <summary>Returns current fallback behavior.</summary>
    public ApproximationMode GetApproximationMode() => _approximationMode;

    /// <summary>Returns true if internal parallel processing is enabled.</summary>
    public bool IsParallelMode => _toUseParallel;

    /// <summary>Returns true if the surface was successfully constructed.</summary>
    public bool IsDone => _report.Status == ResultStatus.Done;

    /// <summary>Returns true if the resulting surface was produced by approximate fallback.</summary>
    public bool IsApproximate => _report.IsApproximate;

    /// <summary>Returns the result state of the last Perform() call.</summary>
    public ResultStatus Status() => _report.Status;

    /// <summary>Returns diagnostics for the last Perform() call.</summary>
    public BuildReport Report() => _report;

    /// <summary>The Gordon surface, frozen. Throws StdFail_NotDone unless <see cref="Perform"/> succeeded.</summary>
    public BSplineSurface Surface()
    {
        if (!IsDone)
        {
            throw new NotDoneException("GeomFill_Gordon::Surface");
        }
        _surface!.Freeze();
        return _surface;
    }
}
