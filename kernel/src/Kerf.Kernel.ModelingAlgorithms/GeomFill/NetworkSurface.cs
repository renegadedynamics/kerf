// Port of: src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_NetworkSurface.hxx
// Port of: src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_NetworkSurface.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2025-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Engine.Foundation.Std;

using Kerf.Engine.Geometry;

using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Splines;

using Kerf.Geometry;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>
/// Low-level Gordon surface construction from a compatible B-spline curve network (explicit, non-periodic,
/// consistently ordered and reparametrised curves): a profile skin, a guide skin and an intersection-grid reference
/// surface, aligned to one knot basis; the result is the profile skin plus the guide skin minus the reference.
/// </summary>
/// <remarks>
/// A working object (decision 21). <see cref="Init"/> copies the arrays and keeps the caller's curves, which it never
/// changes: polynomial families are made compatible through a <see cref="Profiler"/>, which works on copies.
/// <see cref="Surface"/> hands out the surface frozen.
/// </remarks>
internal class NetworkSurface
{
    /// <summary>Result state of the last Perform() call.</summary>
    public enum ResultStatus
    {
        NotStarted,
        Done,
        InvalidInput,
        CurveCompatibilityFailed,
        SkinningFailed,
        ReferenceSurfaceFailed,
        KnotAlignmentFailed,
        RationalDegreeOverflow,
        RationalConstructionFailed,
        ConstructionFailed,
        PeriodicityFailed
    }

    private NCollection_Array1<BSplineCurve3D?> _profiles = new();
    private NCollection_Array1<BSplineCurve3D?> _guides = new();
    private NCollection_Array1<double> _profileParameters = new();
    private NCollection_Array1<double> _guideParameters = new();
    private NCollection_Array2<Point3D> _intersectionPoints = new();
    private NCollection_Array2<double> _intersectionWeights = new();
    private BSplineSurface? _surface;
    private double _tolerance = 0.0;
    private bool _isUClosed = false;
    private bool _isVClosed = false;
    private ResultStatus _status = ResultStatus.NotStarted;

    private static bool CheckParameters(NCollection_Array1<double> parameters)
    {
        if (parameters.Size() < 2)
        {
            return false;
        }
        for (int paramIdx = 1; paramIdx < parameters.Size(); ++paramIdx)
        {
            if (parameters.At(paramIdx) <= parameters.At(paramIdx - 1) + global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                return false;
            }
        }
        return true;
    }

    private static bool CheckWeights(NCollection_Array2<double> weights)
    {
        if (weights.IsEmpty())
        {
            return false;
        }
        foreach (double weight in weights.AsSpan())
        {
            if (weight <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                return false;
            }
        }
        return true;
    }

    private static void ReparametrizeSurface(BSplineSurface surface)
    {
        NCollection_Array1<double> uKnots = new(surface.InternalUKnots());
        NCollection_Array1<double> vKnots = new(surface.InternalVKnots());
        global::Kerf.Engine.Geometry.Splines.BSplCLib.Reparametrize(0.0, 1.0, uKnots);
        global::Kerf.Engine.Geometry.Splines.BSplCLib.Reparametrize(0.0, 1.0, vKnots);
        surface.SetUKnots(uKnots);
        surface.SetVKnots(vKnots);
    }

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

    private static bool HasPeriodicCurve(NCollection_Array1<BSplineCurve3D?> curves)
    {
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            if (curves.At(curveIdx) is null || curves.At(curveIdx)!.IsPeriodic)
            {
                return true;
            }
        }
        return false;
    }

    private static bool IsCompatibleCurveFamily(NCollection_Array1<BSplineCurve3D?> curves)
    {
        if (curves.IsEmpty() || curves.First() is null)
        {
            return false;
        }

        BSplineCurve3D reference = curves.First()!;
        bool isRational = reference.IsRational;
        for (int curveIdx = 1; curveIdx < curves.Size(); ++curveIdx)
        {
            BSplineCurve3D? curve = curves.At(curveIdx);
            if (curve is null || curve.IsRational != isRational || curve.Degree != reference.Degree
                || curve.ControlPointCount != reference.ControlPointCount || curve.KnotCount != reference.KnotCount)
            {
                return false;
            }
            for (int knotIdx = 0; knotIdx < curve.KnotCount; ++knotIdx)
            {
                int knot = knotIdx + 1;
                if (curve.Multiplicity(knot) != reference.Multiplicity(knot)
                    || Math.Abs(curve.Knot(knot) - reference.Knot(knot)) > global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    return false;
                }
            }
        }
        return true;
    }

    private static bool PrepareCurveFamily(NCollection_Array1<BSplineCurve3D?> curves)
    {
        if (HasRationalCurve(curves))
        {
            return IsCompatibleCurveFamily(curves);
        }

        Profiler profiler = new();
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            if (curves.At(curveIdx) is null)
            {
                return false;
            }
            profiler.AddCurve(curves.At(curveIdx)!);
        }

        profiler.Perform(global::Kerf.Engine.Foundation.Precision.PConfusion());
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            curves.ChangeAt(curveIdx) = profiler.InternalCurve(curveIdx + 1) as BSplineCurve3D;
            if (curves.At(curveIdx) is null)
            {
                return false;
            }
        }

        return true;
    }

    private static void MakeInterpolationBasis(NCollection_Array1<double> parameters, out int degree,
                                               NCollection_Array1<double> knots, NCollection_Array1<int> mults,
                                               NCollection_Array1<double> flatKnots, bool atParameters = false)
    {
        int nbParams = parameters.Size();
        degree = Min(3, nbParams - 1);

        int nbInternalKnots = nbParams - degree - 1;
        knots.Resize(1, nbInternalKnots + 2, false);
        mults.Resize(1, nbInternalKnots + 2, false);

        knots.ChangeAt(0) = parameters.At(0);
        mults.ChangeAt(0) = degree + 1;
        for (int knotIdx = 0; knotIdx < nbInternalKnots; ++knotIdx)
        {
            double sum = 0.0;
            for (int paramOffset = 1; paramOffset <= degree; ++paramOffset)
            {
                sum += parameters.At(knotIdx + paramOffset);
            }
            // Kerf: or on the parameters themselves, all but the first and last two (decision 84102)
            knots.ChangeAt(knotIdx + 1) = atParameters ? parameters.At(knotIdx + 2) : sum / (double)degree;
            mults.ChangeAt(knotIdx + 1) = 1;
        }
        knots.ChangeAt(knots.Size() - 1) = parameters.At(parameters.Size() - 1);
        mults.ChangeAt(mults.Size() - 1) = degree + 1;

        flatKnots.Resize(1, degree + nbParams + 1, false);
        int flatIdx = 0;
        for (int knotIdx = 0; knotIdx < knots.Size(); ++knotIdx)
        {
            for (int multIdx = 0; multIdx < mults.At(knotIdx); ++multIdx)
            {
                flatKnots.ChangeAt(flatIdx++) = knots.At(knotIdx);
            }
        }
    }

    private static bool InterpolatePoles(int degree, NCollection_Array1<double> flatKnots,
                                         NCollection_Array1<double> parameters,
                                         NCollection_Array1<int> contactOrders, NCollection_Array1<Point3D> poles,
                                         NCollection_Array1<double>? weights)
    {
        int inversionProblem;
        if (weights is null)
        {
            global::Kerf.Engine.Geometry.Splines.BSplCLib.Interpolate(degree, flatKnots, parameters, contactOrders, poles,
                                 out inversionProblem);
        }
        else
        {
            global::Kerf.Engine.Geometry.Splines.BSplCLib.Interpolate(degree, flatKnots, parameters, contactOrders, poles, weights,
                                 out inversionProblem);
        }
        return inversionProblem == 0;
    }

    private static bool AllUnitWeights(NCollection_Array2<double> weights)
    {
        foreach (double weight in weights.AsSpan())
        {
            if (weight != 1.0)
            {
                return false;
            }
        }
        return true;
    }

    private static double PoleWeight(BSplineCurve3D curve, int poleIdx)
    {
        return curve.IsRational ? curve.Weight(poleIdx) : 1.0;
    }

    private static bool SameKnotRange(NCollection_Array1<double> knots1, NCollection_Array1<double> knots2,
                                      out double start, out double end)
    {
        start = knots1.First();
        end = knots1.Last();
        return Math.Abs(start - knots2.First()) <= global::Kerf.Engine.Foundation.Precision.PConfusion()
               && Math.Abs(end - knots2.Last()) <= global::Kerf.Engine.Foundation.Precision.PConfusion()
               && start < end - global::Kerf.Engine.Foundation.Precision.PConfusion();
    }

    /// <summary>Candidate knot with multiplicity collected before tolerance compaction.</summary>
    private struct KnotEntry
    {
        public double Parameter;
        public int Multiplicity;
    }

    private readonly struct KnotEntryLess : Heap.ILess<KnotEntry>
    {
        public bool Less(KnotEntry left, KnotEntry right) => left.Parameter < right.Parameter;
    }

    /// <summary>Interpolation basis used to skin one curve family.</summary>
    private sealed class SkinningBasis
    {
        public int Degree = 0;
        public NCollection_Array1<double> Knots = new();
        public NCollection_Array1<int> Mults = new();
        public NCollection_Array1<double> FlatKnots = new();

        public void Init(NCollection_Array1<double> parameters, bool atParameters)
        {
            MakeInterpolationBasis(parameters, out Degree, Knots, Mults, FlatKnots, atParameters);
        }
    }

    /// <summary>Evaluates the homogeneous denominator of a B-spline surface.</summary>
    private static double DenominatorValue(BSplineSurface surface, double u, double v)
    {
        SurfaceBSplSLib.HomogeneousD0(u, v, 0, 0, surface.InternalPoles(), surface.InternalWeightsArray(),
                               surface.InternalUKnots(), surface.InternalVKnots(),
                               surface.InternalUMultiplicities(), surface.InternalVMultiplicities(),
                               surface.UDegree, surface.VDegree, true, true, false, false,
                               out double weight, out Point3D _);
        return weight;
    }

    /// <summary>Multiplier for the product of two surface denominators.</summary>
    private sealed class DenominatorProductEvaluator : SurfaceEvaluatorFunction
    {
        private readonly BSplineSurface? _first;
        private readonly BSplineSurface? _second;

        public DenominatorProductEvaluator(BSplineSurface? first, BSplineSurface? second)
        {
            _first = first;
            _second = second;
        }

        public override void Evaluate(int derivativeRequest, double u, double v, out double result,
                                      out int errorCode)
        {
            if (derivativeRequest != 0 || _first is null || _second is null)
            {
                result = 0.0; // OCCT leaves it unwritten
                errorCode = 1;
                return;
            }

            result = DenominatorValue(_first, u, v) * DenominatorValue(_second, u, v);
            errorCode = 0;
        }
    }

    private static bool MakeTripleProductBasis(NCollection_Array1<double> knots, NCollection_Array1<int> mults,
                                               int degree, out int productDegree,
                                               NCollection_Array1<double> productKnots,
                                               NCollection_Array1<int> productMults,
                                               NCollection_Array1<double> productFlatKnots)
    {
        productDegree = 3 * degree;
        if (productDegree > BSplineSurface.MaxDegree)
        {
            return false;
        }

        productKnots.Resize(1, knots.Size(), false);
        productMults.Resize(1, mults.Size(), false);
        int flatLength = 0;
        for (int knotIdx = 0; knotIdx < knots.Size(); ++knotIdx)
        {
            productKnots.ChangeAt(knotIdx) = knots.At(knotIdx);
            if (knotIdx == 0 || knotIdx + 1 == knots.Size())
            {
                productMults.ChangeAt(knotIdx) = productDegree + 1;
            }
            else
            {
                productMults.ChangeAt(knotIdx) = Min(productDegree, 2 * degree + mults.At(knotIdx));
            }
            flatLength += productMults.At(knotIdx);
        }

        productFlatKnots.Resize(1, flatLength, false);
        global::Kerf.Engine.Geometry.Splines.BSplCLib.KnotSequence(productKnots, productMults, productFlatKnots);
        return true;
    }

    private static bool MultiplyByDenominators(BSplineSurface surface, BSplineSurface firstDenominator,
                                               BSplineSurface secondDenominator, int uDegree,
                                               int vDegree, NCollection_Array1<double> uFlatKnots,
                                               NCollection_Array1<double> vFlatKnots,
                                               NCollection_Array2<Point3D> numerator,
                                               NCollection_Array2<double> denominator)
    {
        DenominatorProductEvaluator multiplier = new(firstDenominator, secondDenominator);

        SurfaceBSplSLib.FunctionMultiply(multiplier, surface.UDegree, surface.VDegree, surface.InternalUKnots(),
                                  surface.InternalVKnots(), surface.InternalUMultiplicities(),
                                  surface.InternalVMultiplicities(), surface.InternalPoles(),
                                  surface.InternalWeightsArray(), uFlatKnots, vFlatKnots, uDegree,
                                  vDegree, numerator, denominator, out int status);
        return status == 0;
    }

    private static BSplineSurface? MakeProfileSkin(NCollection_Array1<BSplineCurve3D?> profiles,
                                                        NCollection_Array1<double> profileParameters,
                                                        int vDegree, NCollection_Array1<double> vKnots,
                                                        NCollection_Array1<int> vMults,
                                                        NCollection_Array1<double> vFlatKnots,
                                                        double[]? scales = null)
    {
        BSplineCurve3D baseProfile = profiles.At(0)!;
        // Kerf: a family of polynomial curves is skinned polynomially (decision 3526): interpolating its unit weights
        // gave 1 within rounding, which made the skin rational and the network three times its curves' degree.
        // Kerf: each curve's weights may be scaled by a constant of its own (decision 3549), the curve unchanged, so
        // that the two families' homogeneous forms meet at the contacts
        bool isRational = HasRationalCurve(profiles) || scales is not null;
        NCollection_Array2<Point3D> poles = new(1, baseProfile.ControlPointCount, 1, profiles.Length());
        NCollection_Array2<double> weights = new(1, baseProfile.ControlPointCount, 1, profiles.Length());
        NCollection_Array1<Point3D> column = new(1, profiles.Length());
        NCollection_Array1<double>? columnWeights = isRational ? new(1, profiles.Length()) : null;
        NCollection_Array1<int> contactOrders = new(1, profileParameters.Size());
        contactOrders.Init(0);

        for (int uPoleIdx = 1; uPoleIdx <= baseProfile.ControlPointCount; ++uPoleIdx)
        {
            for (int profileIdx = 0; profileIdx < profiles.Size(); ++profileIdx)
            {
                column.ChangeAt(profileIdx) = profiles.At(profileIdx)!.Pole(uPoleIdx);
                if (columnWeights is not null)
                {
                    columnWeights.ChangeAt(profileIdx) =
                        PoleWeight(profiles.At(profileIdx)!, uPoleIdx) * (scales?[profileIdx] ?? 1.0);
                }
            }
            if (!InterpolatePoles(vDegree, vFlatKnots, profileParameters, contactOrders, column,
                                  columnWeights))
            {
                return null;
            }
            for (int vIdx = 0; vIdx < profiles.Size(); ++vIdx)
            {
                poles.ChangeAt(uPoleIdx - 1, vIdx) = column.At(vIdx);
                if (columnWeights is not null)
                {
                    weights.ChangeAt(uPoleIdx - 1, vIdx) = columnWeights.At(vIdx);
                }
            }
        }

        return isRational
                 ? new BSplineSurface(poles, weights, baseProfile.InternalKnots(), vKnots,
                                      baseProfile.InternalMultiplicities(), vMults, baseProfile.Degree, vDegree)
                 : new BSplineSurface(poles, baseProfile.InternalKnots(), vKnots,
                                      baseProfile.InternalMultiplicities(), vMults, baseProfile.Degree, vDegree);
    }

    private static BSplineSurface? MakeGuideSkin(NCollection_Array1<BSplineCurve3D?> guides,
                                                      NCollection_Array1<double> guideParameters, int uDegree,
                                                      NCollection_Array1<double> uKnots,
                                                      NCollection_Array1<int> uMults,
                                                      NCollection_Array1<double> uFlatKnots,
                                                      double[]? scales = null)
    {
        BSplineCurve3D baseGuide = guides.At(0)!;
        // Kerf: polynomial guides are skinned polynomially, as the profiles are (decision 3526); each guide's weights
        // may be scaled by a constant of its own (decision 3549)
        bool isRational = HasRationalCurve(guides) || scales is not null;
        NCollection_Array2<Point3D> poles = new(1, guides.Length(), 1, baseGuide.ControlPointCount);
        NCollection_Array2<double> weights = new(1, guides.Length(), 1, baseGuide.ControlPointCount);
        NCollection_Array1<Point3D> row = new(1, guides.Length());
        NCollection_Array1<double>? rowWeights = isRational ? new(1, guides.Length()) : null;
        NCollection_Array1<int> contactOrders = new(1, guideParameters.Size());
        contactOrders.Init(0);

        for (int vPoleIdx = 1; vPoleIdx <= baseGuide.ControlPointCount; ++vPoleIdx)
        {
            for (int guideIdx = 0; guideIdx < guides.Size(); ++guideIdx)
            {
                row.ChangeAt(guideIdx) = guides.At(guideIdx)!.Pole(vPoleIdx);
                if (rowWeights is not null)
                {
                    rowWeights.ChangeAt(guideIdx) = PoleWeight(guides.At(guideIdx)!, vPoleIdx) * (scales?[guideIdx] ?? 1.0);
                }
            }
            if (!InterpolatePoles(uDegree, uFlatKnots, guideParameters, contactOrders, row, rowWeights))
            {
                return null;
            }
            for (int uIdx = 0; uIdx < guides.Size(); ++uIdx)
            {
                poles.ChangeAt(uIdx, vPoleIdx - 1) = row.At(uIdx);
                if (rowWeights is not null)
                {
                    weights.ChangeAt(uIdx, vPoleIdx - 1) = rowWeights.At(uIdx);
                }
            }
        }

        return isRational
                 ? new BSplineSurface(poles, weights, uKnots, baseGuide.InternalKnots(), uMults,
                                      baseGuide.InternalMultiplicities(), uDegree, baseGuide.Degree)
                 : new BSplineSurface(poles, uKnots, baseGuide.InternalKnots(), uMults,
                                      baseGuide.InternalMultiplicities(), uDegree, baseGuide.Degree);
    }

    private static double NormalizedKnot(double start, double end, double knot)
    {
        if (Math.Abs(knot - start) <= global::Kerf.Engine.Foundation.Precision.PConfusion())
        {
            return start;
        }
        if (Math.Abs(knot - end) <= global::Kerf.Engine.Foundation.Precision.PConfusion())
        {
            return end;
        }
        return knot;
    }

    /// <summary>Adds knots from one basis to a flat collection, clamping boundary values.</summary>
    private static void CollectKnots(int degree, double start, double end, NCollection_Array1<double> knots,
                                     NCollection_Array1<int> mults, NCollection_LinearVector<KnotEntry> entries)
    {
        for (int knotIdx = 0; knotIdx < knots.Size(); ++knotIdx)
        {
            double knot = NormalizedKnot(start, end, knots.At(knotIdx));
            bool isBoundary = knot == start || knot == end;
            int maxMult = isBoundary ? degree + 1 : degree;
            KnotEntry entry;
            entry.Parameter = knot;
            entry.Multiplicity = Min(mults.At(knotIdx), maxMult);
            entries.Append(entry);
        }
    }

    /// <summary>Sorts candidate knots and keeps the largest multiplicity in each tolerance group.</summary>
    private static void CompactKnots(NCollection_LinearVector<KnotEntry> entries,
                                     NCollection_LinearVector<double> knots, NCollection_LinearVector<int> mults)
    {
        if (entries.IsEmpty())
        {
            return;
        }

        Sorting.Sort(entries.AsSpan(), new KnotEntryLess());

        KnotEntry current = entries.Value(0);
        for (int entryIdx = 1; entryIdx < entries.Size(); ++entryIdx)
        {
            KnotEntry entry = entries.Value(entryIdx);
            if (Math.Abs(entry.Parameter - current.Parameter) <= global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                current.Multiplicity = Max(current.Multiplicity, entry.Multiplicity);
                continue;
            }

            knots.Append(current.Parameter);
            mults.Append(current.Multiplicity);
            current = entry;
        }

        knots.Append(current.Parameter);
        mults.Append(current.Multiplicity);
    }

    private static void UniteKnots(int degree, NCollection_Array1<double> knots1, NCollection_Array1<int> mults1,
                                   NCollection_Array1<double> knots2, NCollection_Array1<int> mults2,
                                   out NCollection_HArray1<double>? mergedKnots,
                                   out NCollection_HArray1<int>? mergedMults)
    {
        // OCCT leaves the caller's null handles unchanged on failure.
        mergedKnots = null;
        mergedMults = null;
        if (!SameKnotRange(knots1, knots2, out double start, out double end))
        {
            return;
        }

        NCollection_LinearVector<KnotEntry> entries = new();
        CollectKnots(degree, start, end, knots1, mults1, entries);
        CollectKnots(degree, start, end, knots2, mults2, entries);

        NCollection_LinearVector<double> knots = new();
        NCollection_LinearVector<int> mults = new();
        CompactKnots(entries, knots, mults);

        if (knots.IsEmpty() || mults.IsEmpty())
        {
            return;
        }

        NCollection_Array1<double> knotArray = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.ToOneBasedArrayView(knots);
        NCollection_Array1<int> multArray = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.ToOneBasedArrayView(mults);
        mergedKnots = new NCollection_HArray1<double>(knotArray);
        mergedMults = new NCollection_HArray1<int>(multArray);
    }

    private static bool AlignSurfaces(BSplineSurface profileSurface, BSplineSurface guideSurface,
                                      BSplineSurface referenceSurface)
    {
        int uDegree = Max(Max(profileSurface.UDegree, guideSurface.UDegree), referenceSurface.UDegree);
        int vDegree = Max(Max(profileSurface.VDegree, guideSurface.VDegree), referenceSurface.VDegree);

        profileSurface.IncreaseDegree(uDegree, vDegree);
        guideSurface.IncreaseDegree(uDegree, vDegree);
        referenceSurface.IncreaseDegree(uDegree, vDegree);

        UniteKnots(uDegree, profileSurface.InternalUKnots(), profileSurface.InternalUMultiplicities(),
                   guideSurface.InternalUKnots(), guideSurface.InternalUMultiplicities(), out var uKnots12,
                   out var uMults12);
        if (uKnots12 is null || uMults12 is null)
        {
            return false;
        }

        UniteKnots(uDegree, uKnots12.Array1(), uMults12.Array1(), referenceSurface.InternalUKnots(),
                   referenceSurface.InternalUMultiplicities(), out var uKnots, out var uMults);
        if (uKnots is null || uMults is null)
        {
            return false;
        }

        UniteKnots(vDegree, profileSurface.InternalVKnots(), profileSurface.InternalVMultiplicities(),
                   guideSurface.InternalVKnots(), guideSurface.InternalVMultiplicities(), out var vKnots12,
                   out var vMults12);
        if (vKnots12 is null || vMults12 is null)
        {
            return false;
        }

        UniteKnots(vDegree, vKnots12.Array1(), vMults12.Array1(), referenceSurface.InternalVKnots(),
                   referenceSurface.InternalVMultiplicities(), out var vKnots, out var vMults);
        if (vKnots is null || vMults is null)
        {
            return false;
        }

        // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
        Cancellation.ThrowIfRequested();
        profileSurface.InsertUKnots(uKnots.Array1(), uMults.Array1(), global::Kerf.Engine.Foundation.Precision.PConfusion(), false);
        guideSurface.InsertUKnots(uKnots.Array1(), uMults.Array1(), global::Kerf.Engine.Foundation.Precision.PConfusion(), false);
        referenceSurface.InsertUKnots(uKnots.Array1(), uMults.Array1(), global::Kerf.Engine.Foundation.Precision.PConfusion(), false);

        // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
        Cancellation.ThrowIfRequested();
        profileSurface.InsertVKnots(vKnots.Array1(), vMults.Array1(), global::Kerf.Engine.Foundation.Precision.PConfusion(), false);
        guideSurface.InsertVKnots(vKnots.Array1(), vMults.Array1(), global::Kerf.Engine.Foundation.Precision.PConfusion(), false);
        referenceSurface.InsertVKnots(vKnots.Array1(), vMults.Array1(), global::Kerf.Engine.Foundation.Precision.PConfusion(), false);
        return true;
    }

    /// <summary>Builds the final network surface by correcting the profile skin with guide deviations.</summary>
    private static BSplineSurface? MakeCorrectedProfileSkin(BSplineSurface profileSurface,
                                                                 BSplineSurface guideSurface,
                                                                 BSplineSurface referenceSurface,
                                                                 ref ResultStatus status)
    {
        if (profileSurface.UControlPointCount != guideSurface.UControlPointCount
            || profileSurface.UControlPointCount != referenceSurface.UControlPointCount
            || profileSurface.VControlPointCount != guideSurface.VControlPointCount
            || profileSurface.VControlPointCount != referenceSurface.VControlPointCount)
        {
            status = ResultStatus.RationalConstructionFailed;
            return null;
        }

        if (!profileSurface.IsURational && !profileSurface.IsVRational && !guideSurface.IsURational
            && !guideSurface.IsVRational && !referenceSurface.IsURational
            && !referenceSurface.IsVRational)
        {
            Span<Point3D> profilePoles = profileSurface.InternalPoles().AsSpan();
            Span<Point3D> guidePoles = guideSurface.InternalPoles().AsSpan();
            Span<Point3D> referencePoles = referenceSurface.InternalPoles().AsSpan();
            NCollection_Array2<Point3D> resultPoles = new(profileSurface.InternalPoles());
            Span<Point3D> result = resultPoles.AsSpan();
            for (int poleIdx = 0; poleIdx < result.Length; ++poleIdx)
            {
                Xyz point = profilePoles[poleIdx].XYZ() + guidePoles[poleIdx].XYZ()
                                - referencePoles[poleIdx].XYZ();
                result[poleIdx] = new Point3D(point);
            }

            return new BSplineSurface(resultPoles, profileSurface.InternalUKnots(),
                                           profileSurface.InternalVKnots(),
                                           profileSurface.InternalUMultiplicities(),
                                           profileSurface.InternalVMultiplicities(), profileSurface.UDegree,
                                           profileSurface.VDegree);
        }

        NCollection_Array1<double> uKnots = new();
        NCollection_Array1<int> uMults = new();
        NCollection_Array1<double> uFlatKnots = new();
        NCollection_Array1<double> vKnots = new();
        NCollection_Array1<int> vMults = new();
        NCollection_Array1<double> vFlatKnots = new();
        int uDegree = 0;
        int vDegree = 0;
        if (!MakeTripleProductBasis(profileSurface.InternalUKnots(), profileSurface.InternalUMultiplicities(),
                                    profileSurface.UDegree, out uDegree, uKnots, uMults, uFlatKnots)
            || !MakeTripleProductBasis(profileSurface.InternalVKnots(),
                                       profileSurface.InternalVMultiplicities(), profileSurface.VDegree,
                                       out vDegree, vKnots, vMults, vFlatKnots))
        {
            status = ResultStatus.RationalDegreeOverflow;
            return null;
        }

        int nbUPoles = uFlatKnots.Length() - uDegree - 1;
        int nbVPoles = vFlatKnots.Length() - vDegree - 1;
        if (nbUPoles < 2 || nbVPoles < 2)
        {
            status = ResultStatus.RationalConstructionFailed;
            return null;
        }

        NCollection_Array2<Point3D> profileNumerator = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<double> profileDenominator = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<Point3D> guideNumerator = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<double> guideDenominator = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<Point3D> referenceNumerator = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<double> referenceDenominator = new(1, nbUPoles, 1, nbVPoles);

        if (!MultiplyByDenominators(profileSurface, guideSurface, referenceSurface, uDegree, vDegree,
                                    uFlatKnots, vFlatKnots, profileNumerator, profileDenominator)
            || !MultiplyByDenominators(guideSurface, profileSurface, referenceSurface, uDegree, vDegree,
                                       uFlatKnots, vFlatKnots, guideNumerator, guideDenominator)
            || !MultiplyByDenominators(referenceSurface, profileSurface, guideSurface, uDegree, vDegree,
                                       uFlatKnots, vFlatKnots, referenceNumerator, referenceDenominator))
        {
            status = ResultStatus.RationalConstructionFailed;
            return null;
        }

        NCollection_Array2<Point3D> resultPoles2 = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<double> resultWeights = new(1, nbUPoles, 1, nbVPoles);
        Span<Point3D> poles = resultPoles2.AsSpan();
        Span<double> weights = resultWeights.AsSpan();
        Span<double> profileDen = profileDenominator.AsSpan();
        Span<double> guideDen = guideDenominator.AsSpan();
        Span<double> referenceDen = referenceDenominator.AsSpan();
        Span<Point3D> profileNum = profileNumerator.AsSpan();
        Span<Point3D> guideNum = guideNumerator.AsSpan();
        Span<Point3D> referenceNum = referenceNumerator.AsSpan();
        for (int poleIdx = 0; poleIdx < poles.Length; ++poleIdx)
        {
            double weight = profileDen[poleIdx];
            if (weight <= global::Kerf.Engine.Foundation.Precision.Confusion() || Math.Abs(guideDen[poleIdx] - weight) > global::Kerf.Engine.Foundation.Precision.Confusion()
                || Math.Abs(referenceDen[poleIdx] - weight) > global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                status = ResultStatus.RationalConstructionFailed;
                return null;
            }

            Xyz numerator = profileNum[poleIdx].XYZ() + guideNum[poleIdx].XYZ() - referenceNum[poleIdx].XYZ();
            weights[poleIdx] = weight;
            poles[poleIdx] = new Point3D(numerator / weight);
        }

        return new BSplineSurface(resultPoles2, resultWeights, uKnots, vKnots, uMults, vMults, uDegree,
                                       vDegree);
    }

    /// <summary>
    /// Kerf (decision 3520): P + G - T taken in homogeneous coordinates, for aligned skins whose families' weights
    /// agree at the contacts (a lifted network): each skin's homogeneous form then holds the other's along the curves,
    /// so the sum holds both families, at the skins' own degree. Null where a weight of the sum isn't positive.
    /// </summary>
    private static BSplineSurface? MakeHomogeneousSum(BSplineSurface profileSurface, BSplineSurface guideSurface,
                                                      BSplineSurface referenceSurface)
    {
        if (profileSurface.UControlPointCount != guideSurface.UControlPointCount
            || profileSurface.UControlPointCount != referenceSurface.UControlPointCount
            || profileSurface.VControlPointCount != guideSurface.VControlPointCount
            || profileSurface.VControlPointCount != referenceSurface.VControlPointCount)
        {
            return null;
        }
        int nbUPoles = profileSurface.UControlPointCount;
        int nbVPoles = profileSurface.VControlPointCount;
        NCollection_Array2<Point3D> poles = new(1, nbUPoles, 1, nbVPoles);
        NCollection_Array2<double> weights = new(1, nbUPoles, 1, nbVPoles);
        for (int uIdx = 1; uIdx <= nbUPoles; ++uIdx)
        {
            for (int vIdx = 1; vIdx <= nbVPoles; ++vIdx)
            {
                double profileWeight = profileSurface.Weight(uIdx, vIdx);
                double guideWeight = guideSurface.Weight(uIdx, vIdx);
                double referenceWeight = referenceSurface.Weight(uIdx, vIdx);
                double weight = profileWeight + guideWeight - referenceWeight;
                if (!RationalWeights.IsAllowed(weight))
                {
                    return null;
                }
                Xyz numerator = profileSurface.Pole(uIdx, vIdx).XYZ() * profileWeight
                                + guideSurface.Pole(uIdx, vIdx).XYZ() * guideWeight
                                - referenceSurface.Pole(uIdx, vIdx).XYZ() * referenceWeight;
                weights.ChangeAt(uIdx - 1, vIdx - 1) = weight;
                poles.ChangeAt(uIdx - 1, vIdx - 1) = new Point3D(numerator / weight);
            }
        }
        return new BSplineSurface(poles, weights, profileSurface.InternalUKnots(), profileSurface.InternalVKnots(),
                                  profileSurface.InternalUMultiplicities(), profileSurface.InternalVMultiplicities(),
                                  profileSurface.UDegree, profileSurface.VDegree);
    }

    private static bool CanSetPeriodic(BSplineSurface surface, bool alongU, double tolerance)
    {
        int nbChecks = alongU ? surface.VControlPointCount : surface.UControlPointCount;
        for (int checkIdx = 1; checkIdx <= nbChecks; ++checkIdx)
        {
            Point3D firstPole = alongU ? surface.Pole(1, checkIdx) : surface.Pole(checkIdx, 1);
            Point3D lastPole = alongU ? surface.Pole(surface.UControlPointCount, checkIdx)
                                         : surface.Pole(checkIdx, surface.VControlPointCount);
            if (firstPole.DistanceTo(lastPole) > tolerance)
            {
                return false;
            }
        }
        return true;
    }

    private static bool IsReadyToBuild(NCollection_Array1<BSplineCurve3D?> profiles,
                                       NCollection_Array1<BSplineCurve3D?> guides,
                                       NCollection_Array1<double> profileParameters,
                                       NCollection_Array1<double> guideParameters,
                                       NCollection_Array2<Point3D> intersectionPoints,
                                       NCollection_Array2<double> intersectionWeights)
    {
        return profiles.Length() >= 2 && guides.Length() >= 2 && !HasPeriodicCurve(profiles)
               && !HasPeriodicCurve(guides) && profiles.Length() == profileParameters.Length()
               && guides.Length() == guideParameters.Length()
               && intersectionPoints.ColLength() == guideParameters.Length()
               && intersectionPoints.RowLength() == profileParameters.Length()
               && intersectionWeights.ColLength() == guideParameters.Length()
               && intersectionWeights.RowLength() == profileParameters.Length()
               && CheckParameters(profileParameters) && CheckParameters(guideParameters)
               && CheckWeights(intersectionWeights);
    }

    // Creates a seam guide through the start points of all closed profiles.
    private static BSplineCurve3D? MakeProfileSeamGuide(NCollection_Array1<BSplineCurve3D?> profiles,
                                                           NCollection_Array1<double> profileParameters)
    {
        NCollection_HArray1<Point3D> points = new(1, profiles.Length());
        NCollection_HArray1<double> parameters = new(1, profileParameters.Length());
        for (int profileIdx = 0; profileIdx < profiles.Size(); ++profileIdx)
        {
            BSplineCurve3D profile = profiles.At(profileIdx)!;
            points.SetValue(profileIdx + 1, profile.Value(profile.FirstParameter));
            parameters.SetValue(profileIdx + 1, profileParameters.At(profileIdx));
        }

        ApiInterpolate interpolator = new(points, parameters, false, global::Kerf.Engine.Foundation.Precision.Confusion());
        interpolator.Perform();
        return interpolator.IsDone ? interpolator.Curve() : null;
    }

    // Completes a closed U-direction interpolation basis at both profile endpoints.
    private static bool CompleteClosedGuideSeam(NCollection_Array1<BSplineCurve3D?> profiles,
                                                NCollection_Array1<double> profileParameters,
                                                NCollection_Array1<BSplineCurve3D?> guides,
                                                NCollection_Array1<double> guideParameters,
                                                NCollection_Array2<Point3D> intersectionPoints,
                                                NCollection_Array2<double> intersectionWeights,
                                                ref NCollection_Array1<BSplineCurve3D?> closedGuides,
                                                ref NCollection_Array1<double> closedGuideParameters,
                                                ref NCollection_Array2<Point3D> closedIntersectionPoints,
                                                ref NCollection_Array2<double> closedIntersectionWeights)
    {
        double profileStart = profiles.At(0)!.FirstParameter;
        double profileEnd = profiles.At(0)!.LastParameter;
        bool needsStartSeam = guideParameters.First() > profileStart + global::Kerf.Engine.Foundation.Precision.PConfusion();
        bool needsEndSeam = guideParameters.Last() < profileEnd - global::Kerf.Engine.Foundation.Precision.PConfusion();
        if (!needsStartSeam && !needsEndSeam)
        {
            return true;
        }

        BSplineCurve3D? seamGuide = null;
        if (needsStartSeam)
        {
            seamGuide = MakeProfileSeamGuide(profiles, profileParameters);
            if (seamGuide is null)
            {
                return false;
            }
        }

        int guideOffset = needsStartSeam ? 1 : 0;
        int nbGuides = guides.Size() + guideOffset + (needsEndSeam ? 1 : 0);
        closedGuides = new NCollection_Array1<BSplineCurve3D?>(1, nbGuides);
        closedGuideParameters = new NCollection_Array1<double>(1, nbGuides);
        if (needsStartSeam)
        {
            closedGuides.ChangeAt(0) = seamGuide;
            closedGuideParameters.ChangeAt(0) = profileStart;
        }
        for (int guideIdx = 0; guideIdx < guides.Size(); ++guideIdx)
        {
            closedGuides.ChangeAt(guideIdx + guideOffset) = guides.At(guideIdx);
            closedGuideParameters.ChangeAt(guideIdx + guideOffset) = guideParameters.At(guideIdx);
        }
        if (needsEndSeam)
        {
            closedGuides.ChangeAt(nbGuides - 1) = needsStartSeam ? seamGuide : guides.At(0);
            closedGuideParameters.ChangeAt(nbGuides - 1) = profileEnd;
        }

        closedIntersectionPoints = new NCollection_Array2<Point3D>(1, nbGuides, 1, intersectionPoints.NbColumns());
        closedIntersectionWeights = new NCollection_Array2<double>(1, nbGuides, 1, intersectionWeights.NbColumns());
        if (needsStartSeam)
        {
            for (int profileIdx = 0; profileIdx < intersectionPoints.NbColumns(); ++profileIdx)
            {
                closedIntersectionPoints.ChangeAt(0, profileIdx) =
                  profiles.At(profileIdx)!.Value(profiles.At(profileIdx)!.FirstParameter);
                closedIntersectionWeights.ChangeAt(0, profileIdx) = PoleWeight(profiles.At(profileIdx)!, 1);
            }
        }
        for (int guideIdx = 0; guideIdx < intersectionPoints.NbRows(); ++guideIdx)
        {
            for (int profileIdx = 0; profileIdx < intersectionPoints.NbColumns(); ++profileIdx)
            {
                closedIntersectionPoints.ChangeAt(guideIdx + guideOffset, profileIdx) =
                  intersectionPoints.At(guideIdx, profileIdx);
                closedIntersectionWeights.ChangeAt(guideIdx + guideOffset, profileIdx) =
                  intersectionWeights.At(guideIdx, profileIdx);
            }
        }
        if (needsEndSeam)
        {
            for (int profileIdx = 0; profileIdx < intersectionPoints.NbColumns(); ++profileIdx)
            {
                closedIntersectionPoints.ChangeAt(nbGuides - 1, profileIdx) =
                  closedIntersectionPoints.At(0, profileIdx);
                closedIntersectionWeights.ChangeAt(nbGuides - 1, profileIdx) =
                  closedIntersectionWeights.At(0, profileIdx);
            }
        }
        return true;
    }

    // Kerf (decision 3520): how far the contact weight ratios may be from a product of a profile factor and a guide
    // factor, in their logarithm, for the families to be taken as consistent without a lift. Rounding in the weights'
    // evaluation is a few units in the last place; anything beyond is a real disagreement, which the lift settles exactly.
    private const double ConsistentRatioTolerance = 1e-13;

    /// <summary>
    /// Kerf (decision 3520): the reference surface's contact weights, consistent with both families, lifting one
    /// family where its weights at the contacts can't be made to agree with the other's.
    /// </summary>
    /// <remarks>
    /// The result is P + G - T (the profile skin, the guide skin, the reference). It holds the profiles only where
    /// G and T agree along each profile, and the guides only where P and T agree along each guide. Each skin interpolates
    /// homogeneously, so along profile i, G is the rational interpolation of the contacts with the guides' weights there,
    /// w_j(v_i), and along guide j, P is that with the profiles' weights there, pi_i(u_j). T, a tensor interpolation with
    /// weights W, agrees with both only if W is proportional to w_j(v_i) along each profile and to pi_i(u_j) along each
    /// guide: only if the ratios R = w_j(v_i) / pi_i(u_j) are a product a_j b_i. Where they are, W = pi_i(u_j) a_j / a_0.
    /// Where they aren't (a mixed network: polynomial profiles, rational guides; or arcs of different spans), one family is
    /// lifted: each curve's numerator and weight are multiplied by one positive spline f, the curve unchanged, with f at
    /// its contacts the ratio that makes its weights there the other family's. The lift raises that family's degree by
    /// the skinning basis's; the family that keeps the surface's degree lowest is lifted, and one whose f isn't positive
    /// (its interpolating spline's poles) isn't used. False, with the status, where neither family can be.
    /// </remarks>
    private static bool MakeConsistentWeights(ref NCollection_Array1<BSplineCurve3D?> profiles,
                                              NCollection_Array1<double> profileParameters, SkinningBasis vBasis,
                                              ref NCollection_Array1<BSplineCurve3D?> guides,
                                              NCollection_Array1<double> guideParameters, SkinningBasis uBasis,
                                              NCollection_Array2<double> referenceWeights, out bool isLifted,
                                              out HomogeneousForm? homogeneous, ref ResultStatus status)
    {
        isLifted = false;
        homogeneous = null;
        int nbGuides = guides.Size();
        int nbProfiles = profiles.Size();
        double[,] profileWeights = new double[nbGuides, nbProfiles];
        double[,] guideWeights = new double[nbGuides, nbProfiles];
        double[,] logRatios = new double[nbGuides, nbProfiles];
        for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
        {
            for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
            {
                double profileWeight = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.CurveWeightAt(
                    profiles.At(profileIdx)!, guideParameters.At(guideIdx));
                double guideWeight = global::Kerf.Engine.Construction.Surfaces.GordonUtilities.CurveWeightAt(
                    guides.At(guideIdx)!, profileParameters.At(profileIdx));
                if (!RationalWeights.IsAllowed(profileWeight) || !RationalWeights.IsAllowed(guideWeight))
                {
                    status = ResultStatus.RationalConstructionFailed;
                    return false;
                }
                profileWeights[guideIdx, profileIdx] = profileWeight;
                guideWeights[guideIdx, profileIdx] = guideWeight;
                logRatios[guideIdx, profileIdx] = Math.Log(guideWeight) - Math.Log(profileWeight);
            }
        }

        double inconsistency = 0.0;
        for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
        {
            for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
            {
                inconsistency = Max(inconsistency, Math.Abs(logRatios[guideIdx, profileIdx] - logRatios[guideIdx, 0]
                                                            - logRatios[0, profileIdx] + logRatios[0, 0]));
            }
        }
        if (inconsistency <= ConsistentRatioTolerance)
        {
            // W = pi_i(u_j) a_j / a_0, a_j = R_j0: proportional to pi along each guide, and to w along each profile
            double first = guideWeights[0, 0] / profileWeights[0, 0];
            for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
            {
                double factor = guideWeights[guideIdx, 0] / profileWeights[guideIdx, 0] / first;
                for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
                {
                    referenceWeights.ChangeAt(guideIdx, profileIdx) = profileWeights[guideIdx, profileIdx] * factor;
                }
            }
            homogeneous = MakeHomogeneousForm(profiles, guides, profileWeights, guideWeights);
            return true;
        }

        // A lift: the profiles' (in u, by the u basis) or the guides' (in v, by the v basis), the lower degree first
        int profileDegree = profiles.At(0)!.Degree;
        int guideDegree = guides.At(0)!.Degree;
        int liftProfilesDegree = Max(Max(profileDegree + uBasis.Degree, uBasis.Degree), Max(guideDegree, vBasis.Degree));
        int liftGuidesDegree = Max(Max(profileDegree, uBasis.Degree), Max(guideDegree + vBasis.Degree, vBasis.Degree));
        bool profilesFirst = liftProfilesDegree <= liftGuidesDegree;
        bool tooHigh = true;
        for (int attempt = 0; attempt < 2; ++attempt)
        {
            bool liftProfiles = profilesFirst == (attempt == 0);
            // The lifted skins are summed in homogeneous coordinates, at their own degree (MakeHomogeneousSum)
            if ((liftProfiles ? liftProfilesDegree : liftGuidesDegree) > BSplineSurface.MaxDegree)
            {
                continue;
            }
            tooHigh = false;
            double[,] factors = new double[nbGuides, nbProfiles];
            for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
            {
                for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
                {
                    factors[guideIdx, profileIdx] = liftProfiles
                        ? guideWeights[guideIdx, profileIdx] / profileWeights[guideIdx, profileIdx]
                        : profileWeights[guideIdx, profileIdx] / guideWeights[guideIdx, profileIdx];
                }
            }
            NCollection_Array1<BSplineCurve3D?>? lifted = liftProfiles
                ? LiftFamily(profiles, guideParameters, uBasis, (curveIdx, contactIdx) => factors[contactIdx, curveIdx])
                : LiftFamily(guides, profileParameters, vBasis, (curveIdx, contactIdx) => factors[curveIdx, contactIdx]);
            if (lifted is null)
            {
                continue;
            }
            isLifted = true;
            if (liftProfiles)
            {
                profiles = lifted;
            }
            else
            {
                guides = lifted;
            }
            // The lifted family's contact weights are now the other's
            for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
            {
                for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
                {
                    referenceWeights.ChangeAt(guideIdx, profileIdx) =
                        liftProfiles ? guideWeights[guideIdx, profileIdx] : profileWeights[guideIdx, profileIdx];
                }
            }
            return true;
        }
        status = tooHigh ? ResultStatus.RationalDegreeOverflow : ResultStatus.RationalConstructionFailed;
        return false;
    }

    /// <summary>
    /// Kerf (decision 3549): constant scales of each curve's weights that make a consistent network's two families
    /// meet in homogeneous coordinates (profile i's weight at guide j equal to guide j's at profile i), and the
    /// reference surface's contact weights, those common values.
    /// </summary>
    private sealed class HomogeneousForm
    {
        public required double[]? ProfileScales;
        public required double[]? GuideScales;
        public required NCollection_Array2<double> Weights;
    }

    // Kerf (decision 3549): how near 1 every scale of a polynomial family must be to be left at exactly 1 (its skin
    // then polynomial): the same rounding allowance as the ratios' consistency
    private const double UnitScaleTolerance = 1e-13;

    /// <summary>
    /// Kerf (decision 3549): for a network whose contact weight ratios R = w_j(v_i) / pi_i(u_j) are a product (checked
    /// by the caller), the constants s_i (profiles) and t_j (guides) with s_i pi_i(u_j) = t_j w_j(v_i): s_i = R_0i / R_00
    /// and t_j = 1 / R_j0, up to one common factor, chosen to leave a polynomial family's scales at 1. Multiplying a
    /// curve's weights by a constant leaves the curve as it is, point for point; only its homogeneous form changes, and
    /// with these the families agree in 4D at every contact, so the network can be summed there (MakeHomogeneousSum).
    /// Null where a scale isn't an allowed weight factor.
    /// </summary>
    private static HomogeneousForm? MakeHomogeneousForm(NCollection_Array1<BSplineCurve3D?> profiles,
                                                        NCollection_Array1<BSplineCurve3D?> guides,
                                                        double[,] profileWeights, double[,] guideWeights)
    {
        int nbGuides = guides.Size();
        int nbProfiles = profiles.Size();
        double ratio00 = guideWeights[0, 0] / profileWeights[0, 0];
        double[] profileScales = new double[nbProfiles];
        double[] guideScales = new double[nbGuides];
        for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
        {
            profileScales[profileIdx] = guideWeights[0, profileIdx] / profileWeights[0, profileIdx] / ratio00;
        }
        for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
        {
            guideScales[guideIdx] = profileWeights[guideIdx, 0] / guideWeights[guideIdx, 0];
        }
        // One common factor is free: a polynomial family's first scale is made 1, so that where all its scales are 1
        // (within rounding) its skin stays polynomial; profiles' first scale is 1 already
        bool profilesPolynomial = !HasRationalCurve(profiles);
        bool guidesPolynomial = !HasRationalCurve(guides);
        if (guidesPolynomial && !profilesPolynomial)
        {
            double common = 1.0 / guideScales[0];
            for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
            {
                profileScales[profileIdx] *= common;
            }
            for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
            {
                guideScales[guideIdx] *= common;
            }
        }
        foreach (double scale in profileScales)
        {
            if (!RationalWeights.IsAllowed(scale))
            {
                return null;
            }
        }
        foreach (double scale in guideScales)
        {
            if (!RationalWeights.IsAllowed(scale))
            {
                return null;
            }
        }
        double[]? keptProfileScales = profilesPolynomial && AllNearOne(profileScales) ? null : profileScales;
        double[]? keptGuideScales = guidesPolynomial && AllNearOne(guideScales) ? null : guideScales;
        NCollection_Array2<double> weights = new(1, nbGuides, 1, nbProfiles);
        for (int guideIdx = 0; guideIdx < nbGuides; ++guideIdx)
        {
            for (int profileIdx = 0; profileIdx < nbProfiles; ++profileIdx)
            {
                // The profile's scaled weight; the guide's, t_j w_j(v_i), is the same within the consistency's rounding
                weights.ChangeAt(guideIdx, profileIdx) =
                    profileWeights[guideIdx, profileIdx] * (keptProfileScales?[profileIdx] ?? 1.0);
            }
        }
        return new HomogeneousForm { ProfileScales = keptProfileScales, GuideScales = keptGuideScales, Weights = weights };
    }

    private static bool AllNearOne(double[] values)
    {
        foreach (double value in values)
        {
            if (!(Math.Abs(value - 1.0) <= UnitScaleTolerance))
            {
                return false;
            }
        }
        return true;
    }

    /// <summary>One-dimensional B-spline function, the lift's factor (decision 3520).</summary>
    private sealed class SplineFactor : EvaluatorFunction
    {
        private readonly int _degree;
        private readonly NCollection_Array1<double> _flatKnots;
        private readonly double[] _poles;

        public SplineFactor(int degree, NCollection_Array1<double> flatKnots, double[] poles)
        {
            _degree = degree;
            _flatKnots = flatKnots;
            _poles = poles;
        }

        public override void Evaluate(int derivativeRequest, ReadOnlySpan<double> startEnd, double parameter,
                                      out double result, out int errorCode)
        {
            if (derivativeRequest != 0)
            {
                result = 0.0;
                errorCode = 1;
                return;
            }
            ReadOnlySpan<int> extrapMode = [_degree, _degree];
            Span<double> value = stackalloc double[1];
            global::Kerf.Engine.Geometry.Splines.BSplCLib.Eval(parameter, false, 0, extrapMode, _degree, _flatKnots, 1,
                                                                _poles, value);
            result = value[0];
            errorCode = 0;
        }
    }

    /// <summary>
    /// Kerf (decision 3520): each curve of a compatible family with its numerator and weight multiplied by a positive
    /// spline on <paramref name="basis"/> that takes <paramref name="factor"/>(curve, contact) at the contacts
    /// (<paramref name="contactParameters"/>, on the curves); the curves are unchanged as point sets and in their
    /// parameter. Null where a factor isn't positive (a pole of its spline isn't), the product fails or the ranges differ.
    /// </summary>
    private static NCollection_Array1<BSplineCurve3D?>? LiftFamily(NCollection_Array1<BSplineCurve3D?> curves,
                                                                  NCollection_Array1<double> contactParameters,
                                                                  SkinningBasis basis, Func<int, int, double> factor)
    {
        BSplineCurve3D reference = curves.At(0)!;
        int degree = reference.Degree;
        int newDegree = degree + basis.Degree;
        if (!SameKnotRange(reference.InternalKnots(), basis.Knots, out double start, out double end)
            || newDegree > BSplineCurve3D.MaxDegree)
        {
            return null;
        }

        // The product's knots: a curve knot of multiplicity m keeps its continuity (degree - m), a basis knot its own
        NCollection_LinearVector<KnotEntry> entries = new();
        for (int knotIdx = 0; knotIdx < reference.KnotCount; ++knotIdx)
        {
            double knot = NormalizedKnot(start, end, reference.Knot(knotIdx + 1));
            bool isBoundary = knot == start || knot == end;
            entries.Append(new KnotEntry
            {
                Parameter = knot,
                Multiplicity = isBoundary ? newDegree + 1 : basis.Degree + reference.Multiplicity(knotIdx + 1)
            });
        }
        for (int knotIdx = 0; knotIdx < basis.Knots.Size(); ++knotIdx)
        {
            double knot = NormalizedKnot(start, end, basis.Knots.At(knotIdx));
            bool isBoundary = knot == start || knot == end;
            entries.Append(new KnotEntry
            {
                Parameter = knot,
                Multiplicity = isBoundary ? newDegree + 1 : degree + basis.Mults.At(knotIdx)
            });
        }
        NCollection_LinearVector<double> knotVector = new();
        NCollection_LinearVector<int> multVector = new();
        CompactKnots(entries, knotVector, multVector);
        NCollection_Array1<double> newKnots = new(1, knotVector.Size());
        NCollection_Array1<int> newMults = new(1, multVector.Size());
        int flatLength = 0;
        for (int knotIdx = 0; knotIdx < knotVector.Size(); ++knotIdx)
        {
            newKnots.ChangeAt(knotIdx) = knotVector.Value(knotIdx);
            newMults.ChangeAt(knotIdx) = Min(multVector.Value(knotIdx), newDegree + 1);
            flatLength += newMults.At(knotIdx);
        }
        NCollection_Array1<double> newFlatKnots = new(1, flatLength);
        global::Kerf.Engine.Geometry.Splines.BSplCLib.KnotSequence(newKnots, newMults, newFlatKnots);
        int nbNewPoles = flatLength - newDegree - 1;

        NCollection_Array1<int> contactOrders = new(1, contactParameters.Size());
        contactOrders.Init(0);
        NCollection_Array1<BSplineCurve3D?> result = new(1, curves.Size());
        for (int curveIdx = 0; curveIdx < curves.Size(); ++curveIdx)
        {
            BSplineCurve3D curve = curves.At(curveIdx)!;
            double[] factorPoles = new double[contactParameters.Size()];
            for (int contactIdx = 0; contactIdx < factorPoles.Length; ++contactIdx)
            {
                factorPoles[contactIdx] = factor(curveIdx, contactIdx);
            }
            global::Kerf.Engine.Geometry.Splines.BSplCLib.Interpolate(basis.Degree, basis.FlatKnots, contactParameters,
                                                                       contactOrders, 1, factorPoles,
                                                                       out int inversionProblem);
            if (inversionProblem != 0)
            {
                return null;
            }
            foreach (double pole in factorPoles)
            {
                // Poles all positive: the factor is positive everywhere (the convex hull), so the weights stay so
                if (!RationalWeights.IsAllowed(pole))
                {
                    return null;
                }
            }

            int nbPoles = curve.ControlPointCount;
            double[] homogeneous = new double[4 * nbPoles];
            for (int poleIdx = 1; poleIdx <= nbPoles; ++poleIdx)
            {
                double weight = PoleWeight(curve, poleIdx);
                Point3D pole = curve.Pole(poleIdx);
                int offset = 4 * (poleIdx - 1);
                homogeneous[offset] = pole.X * weight;
                homogeneous[offset + 1] = pole.Y * weight;
                homogeneous[offset + 2] = pole.Z * weight;
                homogeneous[offset + 3] = weight;
            }
            double[] product = new double[4 * nbNewPoles];
            global::Kerf.Engine.Geometry.Splines.BSplCLib.FunctionMultiply(
                new SplineFactor(basis.Degree, basis.FlatKnots, factorPoles), degree, curve.InternalKnotSequence(), 4,
                homogeneous, newFlatKnots, newDegree, product, out int multiplyStatus);
            if (multiplyStatus != 0)
            {
                return null;
            }

            NCollection_Array1<Point3D> newPoles = new(1, nbNewPoles);
            NCollection_Array1<double> newWeights = new(1, nbNewPoles);
            for (int poleIdx = 0; poleIdx < nbNewPoles; ++poleIdx)
            {
                double weight = product[4 * poleIdx + 3];
                if (!RationalWeights.IsAllowed(weight))
                {
                    return null;
                }
                newWeights.ChangeAt(poleIdx) = weight;
                newPoles.ChangeAt(poleIdx) = new Point3D(product[4 * poleIdx] / weight, product[4 * poleIdx + 1] / weight,
                                                         product[4 * poleIdx + 2] / weight);
            }
            result.ChangeAt(curveIdx) = new BSplineCurve3D(newPoles, newWeights, newKnots, newMults, newDegree);
        }
        return result;
    }

    // The reference surface of a polynomial network: the contact grid interpolated without weights (decision 3526).
    private static BSplineSurface? MakePolynomialReference(SkinningBasis uBasis, SkinningBasis vBasis,
                                                          NCollection_Array1<double> guideParameters,
                                                          NCollection_Array1<double> profileParameters,
                                                          NCollection_Array2<Point3D> intersectionPoints)
    {
        NCollection_Array2<Point3D> referencePoles = new(intersectionPoints);
        SurfaceBSplSLib.Interpolate(uBasis.Degree, vBasis.Degree, uBasis.FlatKnots, vBasis.FlatKnots, guideParameters,
                                    profileParameters, referencePoles, out int inversionProblem);
        if (inversionProblem != 0)
        {
            return null;
        }
        return new BSplineSurface(referencePoles, uBasis.Knots, vBasis.Knots, uBasis.Mults, vBasis.Mults, uBasis.Degree,
                                  vBasis.Degree);
    }

    // The reference surface with its contact weights: the poles premultiplied, interpolated with the weights, and
    // divided back (native's construction; the weights are the consistent ones of decision 3520 where a family is
    // rational, the caller's otherwise)
    private static BSplineSurface? MakeReference(SkinningBasis uBasis, SkinningBasis vBasis,
                                                 NCollection_Array1<double> guideParameters,
                                                 NCollection_Array1<double> profileParameters,
                                                 NCollection_Array2<Point3D> intersectionPoints,
                                                 NCollection_Array2<double> intersectionWeights)
    {
        NCollection_Array2<Point3D> referencePoles = new(intersectionPoints);
        NCollection_Array2<double> referenceWeights = new(intersectionWeights);
        Span<Point3D> poles = referencePoles.AsSpan();
        Span<double> weights = referenceWeights.AsSpan();
        for (int poleIdx = 0; poleIdx < poles.Length; ++poleIdx)
        {
            poles[poleIdx] = new Point3D(poles[poleIdx].XYZ() * weights[poleIdx]);
        }

        SurfaceBSplSLib.Interpolate(uBasis.Degree, vBasis.Degree, uBasis.FlatKnots, vBasis.FlatKnots, guideParameters,
                             profileParameters, referencePoles, referenceWeights, out int inversionProblem);
        if (inversionProblem != 0)
        {
            return null;
        }
        poles = referencePoles.AsSpan();
        weights = referenceWeights.AsSpan();
        for (int poleIdx = 0; poleIdx < poles.Length; ++poleIdx)
        {
            double weight = weights[poleIdx];
            if (!RationalWeights.IsAllowed(weight))
            {
                return null;
            }
            poles[poleIdx] = new Point3D(poles[poleIdx].XYZ() / weight);
        }

        return new BSplineSurface(referencePoles, referenceWeights, uBasis.Knots, vBasis.Knots, uBasis.Mults,
                                  vBasis.Mults, uBasis.Degree, vBasis.Degree);
    }

    /// <summary>
    /// The three surfaces of the Gordon sum, aligned to common knots: the profile skin, the guide skin (each curve's
    /// weights scaled by <paramref name="profileScales"/> / <paramref name="guideScales"/> where given, decision 3549)
    /// and the reference surface through the contacts, with <paramref name="referenceWeights"/>, or without weights
    /// where null (a polynomial network, decision 3526). Null, with the status, where a stage fails.
    /// </summary>
    private static (BSplineSurface Profile, BSplineSurface Guide, BSplineSurface Reference)? MakeSkinsAndReference(
        NCollection_Array1<BSplineCurve3D?> profiles, NCollection_Array1<double> profileParameters, SkinningBasis vBasis,
        NCollection_Array1<BSplineCurve3D?> guides, NCollection_Array1<double> guideParameters, SkinningBasis uBasis,
        NCollection_Array2<Point3D> intersectionPoints, NCollection_Array2<double>? referenceWeights,
        double[]? profileScales, double[]? guideScales, out ResultStatus status)
    {
        BSplineSurface? profileSurface = MakeProfileSkin(profiles, profileParameters, vBasis.Degree,
                                                         vBasis.Knots, vBasis.Mults, vBasis.FlatKnots, profileScales);
        if (profileSurface is null)
        {
            status = ResultStatus.SkinningFailed;
            return null;
        }

        // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
        Cancellation.ThrowIfRequested();
        BSplineSurface? guideSurface = MakeGuideSkin(guides, guideParameters, uBasis.Degree, uBasis.Knots,
                                                     uBasis.Mults, uBasis.FlatKnots, guideScales);
        if (guideSurface is null)
        {
            status = ResultStatus.SkinningFailed;
            return null;
        }

        // The reference surface starts from the same contact grid validated during preparation.
        // Kerf: a network of polynomial curves whose contacts all weigh exactly 1 has a polynomial reference surface,
        // interpolated without weights (decision 3526); native interpolated the unit weights as well, which left them 1
        // within rounding, the reference rational and the network three times its curves' degree
        // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
        Cancellation.ThrowIfRequested();
        BSplineSurface? referenceSurface =
          referenceWeights is null
            ? MakePolynomialReference(uBasis, vBasis, guideParameters, profileParameters, intersectionPoints)
            : MakeReference(uBasis, vBasis, guideParameters, profileParameters, intersectionPoints, referenceWeights);
        if (referenceSurface is null)
        {
            status = ResultStatus.ReferenceSurfaceFailed;
            return null;
        }

        // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
        Cancellation.ThrowIfRequested();
        if (!AlignSurfaces(profileSurface, guideSurface, referenceSurface))
        {
            status = ResultStatus.KnotAlignmentFailed;
            return null;
        }
        status = ResultStatus.Done;
        return (profileSurface, guideSurface, referenceSurface);
    }

    /// <summary>
    /// Kerf (decision 3549): a consistent network's skins built from its curves' scaled weights, its reference through
    /// the common contact weights, and the three summed in homogeneous coordinates. Null where any of it fails (a skin's
    /// interpolated weight or a weight of the sum not positive), for the caller to build the network as before.
    /// </summary>
    private static BSplineSurface? MakeScaledHomogeneousSum(NCollection_Array1<BSplineCurve3D?> profiles,
                                                            NCollection_Array1<double> profileParameters,
                                                            SkinningBasis vBasis, NCollection_Array1<BSplineCurve3D?> guides,
                                                            NCollection_Array1<double> guideParameters, SkinningBasis uBasis,
                                                            NCollection_Array2<Point3D> intersectionPoints,
                                                            HomogeneousForm homogeneous)
    {
        try
        {
            if (MakeSkinsAndReference(profiles, profileParameters, vBasis, guides, guideParameters, uBasis,
                                      intersectionPoints, homogeneous.Weights, homogeneous.ProfileScales,
                                      homogeneous.GuideScales, out _) is not { } scaled)
            {
                return null;
            }
            // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
            Cancellation.ThrowIfRequested();
            return MakeHomogeneousSum(scaled.Profile, scaled.Guide, scaled.Reference);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            // The scaled skins' interpolated weights may leave the allowed range where the unscaled ones don't
            return null;
        }
    }

    private static BSplineSurface? MakeNetworkSurface(NCollection_Array1<BSplineCurve3D?> profiles,
                                                           NCollection_Array1<BSplineCurve3D?> guides,
                                                           NCollection_Array1<double> profileParameters,
                                                           NCollection_Array1<double> guideParameters,
                                                           NCollection_Array2<Point3D> intersectionPoints,
                                                           NCollection_Array2<double> intersectionWeights,
                                                           bool isUClosed, bool knotsAtCurves, ref ResultStatus status)
    {
        status = ResultStatus.ConstructionFailed;

        NCollection_Array1<BSplineCurve3D?> closedGuides = new();
        NCollection_Array1<double> closedGuideParameters = new();
        NCollection_Array2<Point3D> closedIntersectionPoints = new();
        NCollection_Array2<double> closedIntersectionWeights = new();
        bool shouldCompleteUSeam =
          isUClosed
          && (guideParameters.First() > profiles.At(0)!.FirstParameter + global::Kerf.Engine.Foundation.Precision.PConfusion()
              || guideParameters.Last() < profiles.At(0)!.LastParameter - global::Kerf.Engine.Foundation.Precision.PConfusion());
        if (shouldCompleteUSeam
            && !CompleteClosedGuideSeam(profiles, profileParameters, guides, guideParameters,
                                        intersectionPoints, intersectionWeights, ref closedGuides,
                                        ref closedGuideParameters, ref closedIntersectionPoints,
                                        ref closedIntersectionWeights))
        {
            status = ResultStatus.SkinningFailed;
            return null;
        }
        if (shouldCompleteUSeam && !PrepareCurveFamily(closedGuides))
        {
            status = ResultStatus.CurveCompatibilityFailed;
            return null;
        }
        NCollection_Array1<BSplineCurve3D?> aGuides = shouldCompleteUSeam ? closedGuides : guides;
        NCollection_Array1<double> aGuideParameters = shouldCompleteUSeam ? closedGuideParameters : guideParameters;
        NCollection_Array2<Point3D> aIntersectionPoints =
          shouldCompleteUSeam ? closedIntersectionPoints : intersectionPoints;
        NCollection_Array2<double> aIntersectionWeights =
          shouldCompleteUSeam ? closedIntersectionWeights : intersectionWeights;

        SkinningBasis uBasis = new();
        uBasis.Init(aGuideParameters, knotsAtCurves);

        SkinningBasis vBasis = new();
        vBasis.Init(profileParameters, knotsAtCurves);

        // The reference surface's weights: the caller's contact weights, or where a family is rational, the curves'
        NCollection_Array2<double> referenceWeights = new(aIntersectionWeights);
        // Kerf: where either family is rational, the reference's contact weights come from the curves themselves and
        // must agree with both families' weights at the contacts; where they can't, a family is lifted to weights that
        // do (decision 3520). OCCT takes the caller's weights, or all 1 for a mixed network, and misses a family.
        bool isLifted = false;
        HomogeneousForm? homogeneous = null;
        if ((HasRationalCurve(profiles) || HasRationalCurve(aGuides))
            && !MakeConsistentWeights(ref profiles, profileParameters, vBasis, ref aGuides, aGuideParameters, uBasis,
                                      referenceWeights, out isLifted, out homogeneous, ref status))
        {
            return null;
        }
        // Kerf: a consistently weighted rational network is summed in homogeneous coordinates too, at its skins' own
        // degree, its curves' weights scaled to meet there (decision 3549); where a weight of that sum isn't positive,
        // it is built as before, summed in 3D at three times the degree
        if (homogeneous is not null
            && MakeScaledHomogeneousSum(profiles, profileParameters, vBasis, aGuides, aGuideParameters, uBasis,
                                        aIntersectionPoints, homogeneous) is { } consistentSum)
        {
            return consistentSum;
        }
        // (The surface skins below are built from the families as made consistent.)
        if (MakeSkinsAndReference(profiles, profileParameters, vBasis, aGuides, aGuideParameters, uBasis,
                                  aIntersectionPoints,
                                  !HasRationalCurve(profiles) && !HasRationalCurve(aGuides)
                                      && AllUnitWeights(aIntersectionWeights) ? null : referenceWeights,
                                  null, null, out ResultStatus skinStatus) is not { } skins)
        {
            status = skinStatus;
            return null;
        }
        (BSplineSurface profileSurface, BSplineSurface guideSurface, BSplineSurface referenceSurface) = skins;
        // Kerf: a caller's time limit (Cancellation) is observed between the stages (decision 3525)
        Cancellation.ThrowIfRequested();
        // Kerf: a lifted network meets in homogeneous space, so the sum is taken there (decision 3520)
        if (isLifted && MakeHomogeneousSum(profileSurface, guideSurface, referenceSurface) is { } sum)
        {
            return sum;
        }
        return MakeCorrectedProfileSkin(profileSurface, guideSurface, referenceSurface, ref status);
    }

    private static bool ApplyPeriodicity(BSplineSurface surface, bool isUClosed, bool isVClosed,
                                         double tolerance)
    {
        double aTolerance = Max(tolerance, global::Kerf.Engine.Foundation.Precision.Confusion());
        if (isUClosed)
        {
            if (!CanSetPeriodic(surface, true, aTolerance))
            {
                return false;
            }
            surface.SetUPeriodic();
        }

        if (isVClosed)
        {
            if (!CanSetPeriodic(surface, false, aTolerance))
            {
                return false;
            }
            surface.SetVPeriodic();
        }
        return true;
    }

    /// <summary>Creates an empty network surface algorithm.</summary>
    public NetworkSurface()
    {
    }

    /// <summary>
    /// Initializes the algorithm with a compatible profile/guide B-spline network: profiles (U direction) located
    /// at the V parameters <paramref name="profileParameters"/>, guides (V direction) at the U parameters
    /// <paramref name="guideParameters"/>, the contact grid (guides by profiles) and its rational weights, the
    /// tolerance of the closed-seam checks and the closed directions. The arrays are copied; the curves are kept.
    /// </summary>
    public void Init(NCollection_Array1<BSplineCurve3D?> profiles, NCollection_Array1<BSplineCurve3D?> guides,
                     NCollection_Array1<double> profileParameters, NCollection_Array1<double> guideParameters,
                     NCollection_Array2<Point3D> intersectionPoints, NCollection_Array2<double> intersectionWeights,
                     double tolerance, bool isUClosed, bool isVClosed)
    {
        _profiles = new NCollection_Array1<BSplineCurve3D?>(profiles);
        _guides = new NCollection_Array1<BSplineCurve3D?>(guides);
        _profileParameters = new NCollection_Array1<double>(profileParameters);
        _guideParameters = new NCollection_Array1<double>(guideParameters);
        _intersectionPoints = new NCollection_Array2<Point3D>(intersectionPoints);
        _intersectionWeights = new NCollection_Array2<double>(intersectionWeights);
        _tolerance = tolerance;
        _isUClosed = isUClosed;
        _isVClosed = isVClosed;
        _status = ResultStatus.NotStarted;
        _surface = null;
    }

    /// <summary>
    /// Kerf (decision 84102): whether each family is blended by the cubic spline whose knots lie on the other family's
    /// curves (all but the first and last two), not between them at the averages of three parameters as OCCT's do. A
    /// surface that has knots on the curves already then takes none for the blending. Off by default.
    /// </summary>
    public bool KnotsAtCurves { get; set; }

    /// <summary>Performs the pole-based network surface construction.</summary>
    public void Perform()
    {
        _status = ResultStatus.NotStarted;
        _surface = null;

        if (!IsReadyToBuild(_profiles, _guides, _profileParameters, _guideParameters, _intersectionPoints,
                            _intersectionWeights))
        {
            _status = ResultStatus.InvalidInput;
            return;
        }

        try
        {
            if (!PrepareCurveFamily(_profiles) || !PrepareCurveFamily(_guides))
            {
                _status = ResultStatus.CurveCompatibilityFailed;
                return;
            }

            ResultStatus surfaceStatus = ResultStatus.ConstructionFailed;
            _surface = MakeNetworkSurface(_profiles, _guides, _profileParameters, _guideParameters,
                                           _intersectionPoints, _intersectionWeights, _isUClosed,
                                           KnotsAtCurves, ref surfaceStatus);
            if (_surface is null)
            {
                _status = surfaceStatus;
                return;
            }

            if (!ApplyPeriodicity(_surface, _isUClosed, _isVClosed, _tolerance))
            {
                _surface = null;
                _status = ResultStatus.PeriodicityFailed;
                return;
            }
            ReparametrizeSurface(_surface);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            _surface = null;
            _status = ResultStatus.ConstructionFailed;
            return;
        }

        _status = ResultStatus.Done;
    }

    /// <summary>Returns true if the surface was successfully constructed.</summary>
    public bool IsDone => _status == ResultStatus.Done;

    /// <summary>Returns the result state of the last Perform() call.</summary>
    public ResultStatus Status() => _status;

    /// <summary>The constructed surface, frozen. Throws StdFail_NotDone unless <see cref="Perform"/> succeeded.</summary>
    public BSplineSurface Surface()
    {
        if (!IsDone)
        {
            throw new NotDoneException("GeomFill_NetworkSurface::Surface");
        }
        _surface!.Freeze();
        return _surface;
    }
}
