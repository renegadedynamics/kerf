// Port of: src/FoundationClasses/TKMath/BSplSLib/BSplSLib_Cache.hxx
// Port of: src/FoundationClasses/TKMath/BSplSLib/BSplSLib_Cache.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Splines;

/// <summary>
/// A cache of the polynomial coefficients of one span (patch) of a Bezier or B-spline surface, for fast
/// evaluation. The data must be rebuilt (<see cref="BuildCache"/>) when going from span to span
/// (<see cref="IsCacheValid"/>).
/// </summary>
/// <remarks>
/// Mutable: BuildCache changes it (decision 79). OCCT holds the coefficients in an NCollection_HArray2; the port
/// holds an NCollection_Array2 allocated once, in the constructor. Evaluation allocates nothing unless the smaller
/// of the two degrees is above 9 (13 for a non-rational surface), where the derivatives' work array outgrows
/// NCollection_LocalArray's 128-value stack buffer and goes to the heap, in OCCT as here.
/// </remarks>
internal class SurfaceCache : Transient
{
    private readonly bool _isRational;                                 //!< identifies the rationality of Bezier/B-spline surface
    private readonly CacheParams _paramsU, _paramsV;         //!< cache parameters by U and V directions
    // array of poles and weights of calculated cache
    // the array has following structure:
    //       x11 y11 z11 [w11] x12 y12 z12 [w12] ...
    //       x21 y21 z21 [w21] x22 y22 z22 [w22] etc
    // for non-rational surfaces there is no weight;
    // size of array: (max(myDegree)+1) * A*(min(myDegree)+1), where A = 4 or 3
    private readonly NCollection_Array2<double> _polesWeights;
    // Kerf (decisions 3159, 3162, 3169): where a patch may take the stable path (BSplCLib.MayBeStable of the larger
    // degree), the Bezier poles of its derivative of order k along the larger degree and l across, for 1 <= k + l <= 2
    // (block (k, l): max degree + 1 - k rows of (min degree + 1 - l) points, at _blockAt[3 k + l]), used while _bezier
    // says the cached patch is in Bezier form (_polesWeights then holds its Bezier poles in the same layout, not Taylor
    // coefficients, and is block (0, 0)). Built on the first evaluation that needs them (_orders: the total orders
    // built since the patch was cached), from the patch's exact local de Boor poles and knots (_exact: the poles in
    // _polesWeights' layout, then 2 min degree and 2 max degree knots). Where the patch is a Bezier span across
    // (_acrossBezier), the blocks with l > 0 are not built: the derivatives across are differences of the row, as
    // the direct path's (decision 3164).
    // Kerf (review 3, N2): _blocks holds the blocks along, (1, 0) then (2, 0), until a patch needs the blocks across
    // (not _acrossByRows), when it grows to _blocksSize; _scratch is allocated on the first exact build. Most
    // patches (across by rows, no local interval past the threshold) so never allocate either, which at 25 x 25
    // rational saves about 100 kB, on the large-object heap, per fresh adaptor.
    private double[]? _blocks;
    private readonly int[]? _blockAt;
    private readonly int _blocksSize;
    private readonly double[]? _exact;
    private double[]? _scratch;
    // the patch's conversion coefficients (BernsteinForm.ConversionCoefficients) across, then along; computed with
    // order 1
    private readonly double[]? _coefficients;
    private int _orders;
    private bool _acrossBezier;
    // Kerf (decision 3169): the derivatives across by differences of the row (no blocks with l > 0): a Bezier span
    // across, or one with no local interval more than 3 times the span (BernsteinForm.NeedsExactDerivatives)
    private bool _acrossByRows;
    // Kerf (decision 3169): the cache's local parameter s is taken about the span's middle as rounded
    // (SpanStart + SpanLength / 2), the Bernstein form is on the exact span: the rounded middle's offset from the
    // exact one, in units of s (along the larger degree, then across), added to s before the Bernstein parameter
    private double _maxShift, _minShift;
    private bool _bezier;
    // Kerf (decision 84208): the rows along the larger degree at one parameter there, kept once a second evaluation in a row
    // asks at it (an integration runs along the smaller one with the larger fixed). A row depends on the patch, the
    // parameter and the block alone
    private KeptRows? _keptRows;
    private double _rowsLastAt = double.NaN;

    // The rows at one parameter, block (k, l)'s at 3 k + l row lengths; Held says which are filled, set after they are, so an
    // evaluation on another thread reads a whole row or none
    private sealed class KeptRows(double at, int blocks, int width)
    {
        public readonly double At = at;
        public readonly int Blocks = blocks;
        public readonly double[] Rows = new double[blocks * width];
        public int Held;
    }

    // Kerf: how many rows this thread has evaluated (for the tests)
    [ThreadStatic] internal static int s_rowsEvaluated;

    /// <summary>
    /// Prepares the cache of a surface of the given degrees, periodicity and flat knots (knots with repetitions)
    /// along U and V; <paramref name="weights"/> only says whether the surface is rational.
    /// </summary>
    public SurfaceCache(int degreeU,
                          bool periodicU,
                          NCollection_Array1<double> flatKnotsU,
                          int degreeV,
                          bool periodicV,
                          NCollection_Array1<double> flatKnotsV,
                          NCollection_Array2<double>? weights = null)
    {
        _isRational = weights != null;
        _paramsU = new CacheParams(degreeU, periodicU, flatKnotsU);
        _paramsV = new CacheParams(degreeV, periodicV, flatKnotsV);
        int minDegree = Min(degreeU, degreeV);
        int maxDegree = Max(degreeU, degreeV);
        int pwColNumber = (_isRational ? 4 : 3);
        _polesWeights = new NCollection_Array2<double>(1, maxDegree + 1, 1, pwColNumber * (minDegree + 1));
        if (global::Kerf.Engine.Geometry.Splines.BSplCLib.MayBeStable(maxDegree, _isRational))
        {
            int cols = pwColNumber * (minDegree + 1);
            _blockAt = new int[9];
            int size = 0;
            // the blocks along first, (1, 0) and (2, 0), then the blocks across, (0, 1), (0, 2) and (1, 1)
            foreach (int at in (ReadOnlySpan<int>)[3, 6, 1, 2, 4])
            {
                int k = at / 3, l = at % 3;
                _blockAt[at] = size;
                if (k <= maxDegree && l <= minDegree)
                {
                    size += (maxDegree + 1 - k) * pwColNumber * (minDegree + 1 - l);
                }
                if (at == 6)
                {
                    _blocks = new double[size];
                }
            }
            _blocksSize = size;
            _exact = new double[(maxDegree + 1) * cols + 2 * minDegree + 2 * maxDegree];
            _coefficients = new double[global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficientCount(minDegree)
                                       + global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficientCount(maxDegree)];
        }
    }

    /// <summary>True if the cached span is the one of the point (<paramref name="parameterU"/>, <paramref name="parameterV"/>).</summary>
    public bool IsCacheValid(double parameterU, double parameterV)
    {
        return _paramsU.IsCacheValid(parameterU) && _paramsV.IsCacheValid(parameterV);
    }

    /// <summary>
    /// Kerf (decision 3168): true if the cached patch is in Bernstein form (the stable path) and the point lies
    /// outside it in either direction (see <see cref="Cache.ExtrapolatesBernstein"/>): the adaptor then evaluates the
    /// surface itself. False at once on OCCT's path.
    /// </summary>
    public bool ExtrapolatesBernstein(double parameterU, double parameterV)
    {
        return _bezier && (_paramsU.IsOffSpan(parameterU) || _paramsV.IsOffSpan(parameterV));
    }

    /// <summary>Kerf: the knot spans this cache was built for (decision 3069).</summary>
    internal (int U, int V) Spans => (_paramsU.SpanIndex, _paramsV.SpanIndex);

    /// <summary>
    /// Kerf: the knot spans <see cref="BuildCache"/> would build this cache for at (<paramref name="parameterU"/>,
    /// <paramref name="parameterV"/>), without building it (decision 3069).
    /// </summary>
    internal (int U, int V) SpansOf(double parameterU, double parameterV, NCollection_Array1<double> flatKnotsU, NCollection_Array1<double> flatKnotsV)
        => (_paramsU.SpanIndexOf(parameterU, flatKnotsU), _paramsV.SpanIndexOf(parameterV, flatKnotsV));

    /// <summary>
    /// Recomputes the cache for the span of (<paramref name="parameterU"/>, <paramref name="parameterV"/>),
    /// without checking whether it is valid.
    /// </summary>
    internal void BuildCache(double parameterU,
                             double parameterV,
                             NCollection_Array1<double> flatKnotsU,
                             NCollection_Array1<double> flatKnotsV,
                             NCollection_Array2<Point3D> poles,
                             NCollection_Array2<double>? weights = null)
    {
        // Normalize the parameters for periodical B-splines
        double newParamU = _paramsU.PeriodicNormalization(parameterU);
        double newParamV = _paramsV.PeriodicNormalization(parameterV);

        _paramsU.LocateParameter(ref newParamU, flatKnotsU);
        _paramsV.LocateParameter(ref newParamV, flatKnotsV);

        // BSplSLib uses different convention for span parameters than BSplCLib
        // (Start is in the middle of the span and length is half-span),
        // thus we need to amend them here
        double spanLengthU = 0.5 * _paramsU.SpanLength;
        double spanStartU = _paramsU.SpanStart + spanLengthU;
        double spanLengthV = 0.5 * _paramsV.SpanLength;
        double spanStartV = _paramsV.SpanStart + spanLengthV;

        // Calculate new cache data
        (_keptRows, _rowsLastAt) = (null, double.NaN);
        _bezier = SurfaceBSplSLib.BuildCache(spanStartU,
                            spanStartV,
                            spanLengthU,
                            spanLengthV,
                            _paramsU.IsPeriodic,
                            _paramsV.IsPeriodic,
                            _paramsU.Degree,
                            _paramsV.Degree,
                            _paramsU.SpanIndex,
                            _paramsV.SpanIndex,
                            flatKnotsU,
                            flatKnotsV,
                            poles,
                            weights,
                            _polesWeights,
                            _blocks is not null,
                            _exact);
        if (_bezier)
        {
            // Kerf (decisions 3159, 3169): the poles times their binomials along the larger degree, for
            // BernsteinForm.Evaluate; the derivative blocks are built when first needed (EnsureBlocks)
            int maxDegree = Max(_paramsU.Degree, _paramsV.Degree);
            int minDegree = Min(_paramsU.Degree, _paramsV.Degree);
            ReadOnlySpan<double> knotsMin = _exact.AsSpan((maxDegree + 1) * _polesWeights.RowLength(), 2 * minDegree);
            _acrossBezier = minDegree < 1 || global::Kerf.Engine.Geometry.Splines.BernsteinForm.IsBezierSpan(minDegree, knotsMin);
            _acrossByRows = _acrossBezier || !global::Kerf.Engine.Geometry.Splines.BernsteinForm.NeedsExactDerivatives(minDegree, knotsMin);
            ReadOnlySpan<double> knotsMax = _exact.AsSpan((maxDegree + 1) * _polesWeights.RowLength() + 2 * minDegree, 2 * maxDegree);
            double shiftU = (spanStartU - _paramsU.SpanStart - spanLengthU) / spanLengthU;
            double shiftV = (spanStartV - _paramsV.SpanStart - spanLengthV) / spanLengthV;
            bool isMaxU = _paramsU.Degree > _paramsV.Degree;
            (_maxShift, _minShift) = isMaxU ? (shiftU, shiftV) : (shiftV, shiftU);
            _orders = 0;
            if (_acrossByRows && !global::Kerf.Engine.Geometry.Splines.BernsteinForm.NeedsExactDerivatives(maxDegree, knotsMax))
            {
                // Kerf (decision 3169): neither direction has a local interval more than 3 times the span: the blocks
                // (1, 0) and (2, 0) by differences of the Bezier poles along, at once (round 5's way, O(degree) per
                // order), before the poles take their binomials
                BuildBlocksByDifferences(maxDegree);
                _orders = 2;
            }
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.ScaleByBinomials(_polesWeights.AsSpan(), maxDegree + 1, _polesWeights.RowLength());
        }
    }

    // Kerf (decision 3169): blocks (1, 0) and (2, 0) as round 5 took them: differences of the patch's Bezier poles along
    // the larger degree (before their binomials), each order's then scaled by its binomials
    private void BuildBlocksByDifferences(int maxDegree)
    {
        int width = _polesWeights.RowLength();
        ReadOnlySpan<double> source = _polesWeights.AsSpan();
        for (int k = 1; k <= Min(2, maxDegree); k++)
        {
            int count = maxDegree + 2 - k;
            Span<double> target = _blocks.AsSpan(_blockAt![3 * k], (count - 1) * width);
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.Differences(source, count, width, 0.5 * (count - 1), target);
            source = target;
        }
        for (int k = 1; k <= Min(2, maxDegree); k++)
        {
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.ScaleByBinomials(_blocks.AsSpan(_blockAt![3 * k]), maxDegree + 1 - k, width);
        }
    }

    /// <summary>
    /// Kerf (decision 3169): builds the derivative blocks of total order up to <paramref name="order"/> (at most 2)
    /// for the cached Bezier patch, once per patch: block (k, l) takes, for each row along the larger degree, the
    /// divided differences across of the exact de Boor poles l times, converted to Bezier form across; then the
    /// divided differences of those rows along k times, converted to Bezier form along
    /// (<see cref="BernsteinForm.DerivativeFromDeBoor"/>). Each direction is differenced while still in de Boor form,
    /// so the conversions' rounding stays at the size of the block's own poles; differences of the cached Bezier
    /// poles lost up to (degree / h)^order times it on a span of relative length h between longer spans (review 2,
    /// B1). Derivatives are in the cache's local parameters s in [-1, 1] (scale: half the span).
    /// </summary>
    private void EnsureBlocks(int order)
    {
        int top = Min(order, 2);
        if (_orders >= top)
        {
            return;
        }
        bool isMaxU = _paramsU.Degree > _paramsV.Degree;
        int maxDegree = Max(_paramsU.Degree, _paramsV.Degree);
        int minDegree = Min(_paramsU.Degree, _paramsV.Degree);
        int cols = _polesWeights.RowLength();
        // Kerf (review 3, N2): the blocks across and the scratch, allocated once per cache on the first patch to need them
        if (!_acrossByRows && _blocks!.Length < _blocksSize)
        {
            Array.Resize(ref _blocks, _blocksSize);
        }
        _scratch ??= new double[2 * (maxDegree + 1) * cols + cols];
        double halfMax = 0.5 * (isMaxU ? _paramsU : _paramsV).SpanLength;
        double halfMin = 0.5 * (isMaxU ? _paramsV : _paramsU).SpanLength;
        int dimension = _isRational ? 4 : 3;
        ReadOnlySpan<double> exact = _exact;
        ReadOnlySpan<double> knotsMin = exact.Slice((maxDegree + 1) * cols, 2 * minDegree);
        ReadOnlySpan<double> knotsMax = exact.Slice((maxDegree + 1) * cols + 2 * minDegree, 2 * maxDegree);
        int minCount = global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficientCount(minDegree);
        Span<double> coefficientsMin = _coefficients.AsSpan(0, minCount);
        Span<double> coefficientsMax = _coefficients.AsSpan(minCount);
        if (_orders == 0)
        {
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficients(minDegree, knotsMin, coefficientsMin);
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficients(maxDegree, knotsMax, coefficientsMax);
        }
        // across[l]: each row's order-l derivative across, in Bezier form across (still de Boor along), computed once
        // for all the blocks (k, l) this call builds
        Span<double> across = _scratch.AsSpan(0, (maxDegree + 1) * cols);
        Span<double> work = _scratch.AsSpan((maxDegree + 1) * cols, (maxDegree + 1) * cols);
        Span<double> row = _scratch.AsSpan(2 * (maxDegree + 1) * cols, cols);
        for (int l = 0; l <= Min(top, minDegree); l++)
        {
            if (l > 0 && _acrossByRows)
            {
                break;
            }
            int kFirst = Max(Max(_orders + 1 - l, 0), l == 0 ? 1 : 0);
            int kLast = Min(top - l, maxDegree);
            if (kFirst > kLast)
            {
                continue;
            }
            int width = (minDegree + 1 - l) * dimension;
            for (int pr = 0; pr <= maxDegree; pr++)
            {
                ReadOnlySpan<double> source = exact.Slice(pr * cols, cols);
                if (_acrossBezier)
                {
                    // l = 0 here: across, the de Boor poles are the Bezier poles (otherwise converted below, order 0)
                    source.CopyTo(across[(pr * width)..]);
                    continue;
                }
                source.CopyTo(row);
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.DerivativeFromDeBoor(minDegree, l, knotsMin, coefficientsMin, halfMin, dimension, row);
                row[..width].CopyTo(across[(pr * width)..]);
            }
            for (int k = kFirst; k <= kLast; k++)
            {
                Span<double> rows = work[..((maxDegree + 1) * width)];
                across[..rows.Length].CopyTo(rows);
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.DerivativeFromDeBoor(maxDegree, k, knotsMax, coefficientsMax, halfMax, width, rows);
                Span<double> block = _blocks.AsSpan(_blockAt![3 * k + l], (maxDegree + 1 - k) * width);
                rows[..block.Length].CopyTo(block);
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.ScaleByBinomials(block, maxDegree + 1 - k, width);
            }
        }
        _orders = top;
    }

    /// <summary>The point of the surface at (<paramref name="u"/>, <paramref name="v"/>).</summary>
    public void D0(double u, double v, out Point3D point)
    {
        var (localU, localV) = ToLocalParamsD0(u, v, _paramsU, _paramsV);
        D0Local(localU, localV, out point);
    }

    /// <summary>
    /// The point at the local parameters in [-1, 1], (U - SpanMid) / SpanHalfLen and the same for V; skips the
    /// periodic normalization and the local parameter computation.
    /// </summary>
    public void D0Local(double localU, double localV, out Point3D point)
    {
        ReadOnlySpan<double> polesArray = _polesWeights.AsSpan();
        Span<double> aPoint = stackalloc double[4];

        int dimension = _isRational ? 4 : 3;
        int cacheCols = _polesWeights.RowLength();
        bool isMaxU = (_paramsU.Degree > _paramsV.Degree);
        int minDegree = Min(_paramsU.Degree, _paramsV.Degree);
        int maxDegree = Max(_paramsU.Degree, _paramsV.Degree);
        var (minParam, maxParam) = isMaxU ? (localV, localU) : (localU, localV);

        // Array for intermediate results (at most 4 * 26 = 104 values)
        Span<double> transientCoeffs = stackalloc double[cacheCols];

        if (_bezier)
        {
            // Kerf (decisions 3159, 3164): Horner in t / (1 - t) along the larger degree, then across the row it
            // leaves (the binomials taken on the fly there, the row being new at every call)
            double maxS = maxParam + _maxShift, minS = minParam + _minShift;
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.Evaluate(0.5 + 0.5 * maxS, 0.5 - 0.5 * maxS, maxDegree, polesArray, cacheCols, transientCoeffs);
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.EvaluateWithBinomials(0.5 + 0.5 * minS, 0.5 - 0.5 * minS, minDegree, transientCoeffs, dimension, 1.0, aPoint);
        }
        else
        {
            // Calculate intermediate value of cached polynomial along variable with maximal degree
            global::Kerf.Engine.Numerics.Polynomials.PLib.NoDerivativeEvalPolynomial(maxParam,
                                            maxDegree,
                                            cacheCols,
                                            maxDegree * cacheCols,
                                            polesArray,
                                            transientCoeffs);

            // Calculate total value along variable with minimal degree
            global::Kerf.Engine.Numerics.Polynomials.PLib.NoDerivativeEvalPolynomial(minParam,
                                            minDegree,
                                            dimension,
                                            dimension * minDegree,
                                            transientCoeffs,
                                            aPoint);
        }

        point = new Point3D(aPoint[0], aPoint[1], aPoint[2]);
        if (_isRational)
        {
            point = new Point3D(point.XYZ().Divided(aPoint[3]));
        }
    }

    /// <summary>The point and first derivatives at the local parameters in [-1, 1] (see <see cref="D0Local"/>).</summary>
    public void D1Local(double localU, double localV, out Point3D point, out Vector3D tangentU,
                        out Vector3D tangentV)
    {
        Span<double> pntDeriv = stackalloc double[16]; // Result storage for D1, zero-initialized
        EvaluatePolynomials(_polesWeights,
                            _paramsU,
                            _paramsV,
                            _isRational,
                            localU,
                            localV,
                            1,
                            1,
                            pntDeriv,
                            _bezier ? this : null);

        // After RationalDerivative (for rational surfaces), the output dimension is 3 (not 4)
        // because weights have been processed out
        const int dimension = 3;

        point = new Point3D(pntDeriv[0], pntDeriv[1], pntDeriv[2]);

        // Tangents are stored after the point coordinates
        // Order depends on which parameter has higher degree
        // If U degree > V degree: layout is [P, DV, DU, ...]
        // If V degree >= U degree: layout is [P, DU, DV, ...]
        if (_paramsU.Degree > _paramsV.Degree)
        {
            tangentV = new Vector3D(pntDeriv[dimension],
                                     pntDeriv[dimension + 1],
                                     pntDeriv[dimension + 2]);
            tangentU = new Vector3D(pntDeriv[dimension << 1],
                                     pntDeriv[(dimension << 1) + 1],
                                     pntDeriv[(dimension << 1) + 2]);
        }
        else
        {
            tangentU = new Vector3D(pntDeriv[dimension],
                                     pntDeriv[dimension + 1],
                                     pntDeriv[dimension + 2]);
            tangentV = new Vector3D(pntDeriv[dimension << 1],
                                     pntDeriv[(dimension << 1) + 1],
                                     pntDeriv[(dimension << 1) + 2]);
        }

        // Use direct division for better numerical stability with very small span lengths
        double spanLengthU = 0.5 * _paramsU.SpanLength;
        double spanLengthV = 0.5 * _paramsV.SpanLength;
        tangentU = tangentU.Divided(spanLengthU);
        tangentV = tangentV.Divided(spanLengthV);
    }

    /// <summary>
    /// The point and derivatives up to the second order at the local parameters in [-1, 1] (see
    /// <see cref="D0Local"/>).
    /// </summary>
    public void D2Local(double localU, double localV, out Point3D point, out Vector3D tangentU,
                        out Vector3D tangentV, out Vector3D curvatureU, out Vector3D curvatureV,
                        out Vector3D curvatureUV)
    {
        Span<double> pntDeriv = stackalloc double[36]; // Result storage for D2, zero-initialized
        EvaluatePolynomials(_polesWeights,
                            _paramsU,
                            _paramsV,
                            _isRational,
                            localU,
                            localV,
                            2,
                            2,
                            pntDeriv,
                            _bezier ? this : null);

        // After RationalDerivative (for rational surfaces), the output dimension is 3 (not 4)
        // because weights have been processed out
        const int dimension = 3;
        const int shift = dimension; // Shift for first derivatives
        const int shift2 = dimension << 1;
        const int shift3 = shift2 + dimension;
        const int shift4 = shift3 + dimension;
        const int shift6 = 6 * dimension;

        point = new Point3D(pntDeriv[0], pntDeriv[1], pntDeriv[2]);

        // Derivatives are stored consecutively
        // If Max=U (U degree > V degree):
        // [0]=P, [Dim]=DV, [2Dim]=DVV
        // [3Dim]=DU, [4Dim]=DUV
        // [6Dim]=DUU
        if (_paramsU.Degree > _paramsV.Degree)
        {
            tangentV = new Vector3D(pntDeriv[shift], pntDeriv[shift + 1], pntDeriv[shift + 2]);
            curvatureV = new Vector3D(pntDeriv[shift2], pntDeriv[shift2 + 1], pntDeriv[shift2 + 2]);
            tangentU = new Vector3D(pntDeriv[shift3], pntDeriv[shift3 + 1], pntDeriv[shift3 + 2]);
            curvatureUV = new Vector3D(pntDeriv[shift4], pntDeriv[shift4 + 1], pntDeriv[shift4 + 2]);
            curvatureU = new Vector3D(pntDeriv[shift6], pntDeriv[shift6 + 1], pntDeriv[shift6 + 2]);
        }
        else
        {
            // If Max=V (V degree >= U degree):
            // [0]=P, [Dim]=DU, [2Dim]=DUU
            // [3Dim]=DV, [4Dim]=DUV (DVU is symmetric)
            // [6Dim]=DVV
            tangentU = new Vector3D(pntDeriv[shift], pntDeriv[shift + 1], pntDeriv[shift + 2]);
            curvatureU = new Vector3D(pntDeriv[shift2], pntDeriv[shift2 + 1], pntDeriv[shift2 + 2]);
            tangentV = new Vector3D(pntDeriv[shift3], pntDeriv[shift3 + 1], pntDeriv[shift3 + 2]);
            curvatureUV = new Vector3D(pntDeriv[shift4], pntDeriv[shift4 + 1], pntDeriv[shift4 + 2]);
            curvatureV = new Vector3D(pntDeriv[shift6], pntDeriv[shift6 + 1], pntDeriv[shift6 + 2]);
        }

        // Use direct division for better numerical stability with very small span lengths
        double spanLengthU = 0.5 * _paramsU.SpanLength;
        double spanLengthV = 0.5 * _paramsV.SpanLength;
        double spanLengthU2 = spanLengthU * spanLengthU;
        double spanLengthV2 = spanLengthV * spanLengthV;
        tangentU = tangentU.Divided(spanLengthU);
        tangentV = tangentV.Divided(spanLengthV);
        curvatureU = curvatureU.Divided(spanLengthU2);
        curvatureV = curvatureV.Divided(spanLengthV2);
        curvatureUV = curvatureUV.Divided(spanLengthU * spanLengthV);
    }

    /// <summary>The point and first derivatives of the surface at (<paramref name="u"/>, <paramref name="v"/>).</summary>
    public void D1(double u, double v, out Point3D point, out Vector3D tangentU, out Vector3D tangentV)
    {
        // Use the same inverse values for both parameter transformation and derivative scaling
        // to maintain numerical consistency with the original implementation
        var (localU, localV) = ToLocalParams(u, v, _paramsU, _paramsV, out double invU, out double invV);

        Span<double> pntDeriv = stackalloc double[16];
        EvaluatePolynomials(_polesWeights,
                            _paramsU,
                            _paramsV,
                            _isRational,
                            localU,
                            localV,
                            1,
                            1,
                            pntDeriv,
                            _bezier ? this : null);

        const int dimension = 3;
        point = new Point3D(pntDeriv[0], pntDeriv[1], pntDeriv[2]);

        if (_paramsU.Degree > _paramsV.Degree)
        {
            tangentV = new Vector3D(pntDeriv[dimension],
                                     pntDeriv[dimension + 1],
                                     pntDeriv[dimension + 2]);
            tangentU = new Vector3D(pntDeriv[dimension << 1],
                                     pntDeriv[(dimension << 1) + 1],
                                     pntDeriv[(dimension << 1) + 2]);
        }
        else
        {
            tangentU = new Vector3D(pntDeriv[dimension],
                                     pntDeriv[dimension + 1],
                                     pntDeriv[dimension + 2]);
            tangentV = new Vector3D(pntDeriv[dimension << 1],
                                     pntDeriv[(dimension << 1) + 1],
                                     pntDeriv[(dimension << 1) + 2]);
        }

        // Scale derivatives using the same inverse values used for parameter transformation
        tangentU = tangentU.Multiplied(invU);
        tangentV = tangentV.Multiplied(invV);
    }

    /// <summary>
    /// The point and derivatives up to the second order of the surface at (<paramref name="u"/>,
    /// <paramref name="v"/>).
    /// </summary>
    public void D2(double u, double v, out Point3D point, out Vector3D tangentU, out Vector3D tangentV,
                   out Vector3D curvatureU, out Vector3D curvatureV, out Vector3D curvatureUV)
    {
        // Use the same inverse values for both parameter transformation and derivative scaling
        // to maintain numerical consistency with the original implementation
        var (localU, localV) = ToLocalParams(u, v, _paramsU, _paramsV, out double invU, out double invV);

        Span<double> pntDeriv = stackalloc double[36];
        EvaluatePolynomials(_polesWeights,
                            _paramsU,
                            _paramsV,
                            _isRational,
                            localU,
                            localV,
                            2,
                            2,
                            pntDeriv,
                            _bezier ? this : null);

        const int dimension = 3;
        const int shift = dimension;
        const int shift2 = dimension << 1;
        const int shift3 = shift2 + dimension;
        const int shift4 = shift3 + dimension;
        const int shift6 = 6 * dimension;

        point = new Point3D(pntDeriv[0], pntDeriv[1], pntDeriv[2]);

        if (_paramsU.Degree > _paramsV.Degree)
        {
            tangentV = new Vector3D(pntDeriv[shift], pntDeriv[shift + 1], pntDeriv[shift + 2]);
            curvatureV = new Vector3D(pntDeriv[shift2], pntDeriv[shift2 + 1], pntDeriv[shift2 + 2]);
            tangentU = new Vector3D(pntDeriv[shift3], pntDeriv[shift3 + 1], pntDeriv[shift3 + 2]);
            curvatureUV = new Vector3D(pntDeriv[shift4], pntDeriv[shift4 + 1], pntDeriv[shift4 + 2]);
            curvatureU = new Vector3D(pntDeriv[shift6], pntDeriv[shift6 + 1], pntDeriv[shift6 + 2]);
        }
        else
        {
            tangentU = new Vector3D(pntDeriv[shift], pntDeriv[shift + 1], pntDeriv[shift + 2]);
            curvatureU = new Vector3D(pntDeriv[shift2], pntDeriv[shift2 + 1], pntDeriv[shift2 + 2]);
            tangentV = new Vector3D(pntDeriv[shift3], pntDeriv[shift3 + 1], pntDeriv[shift3 + 2]);
            curvatureUV = new Vector3D(pntDeriv[shift4], pntDeriv[shift4 + 1], pntDeriv[shift4 + 2]);
            curvatureV = new Vector3D(pntDeriv[shift6], pntDeriv[shift6 + 1], pntDeriv[shift6 + 2]);
        }

        // Scale derivatives using the same inverse values used for parameter transformation
        tangentU = tangentU.Multiplied(invU);
        tangentV = tangentV.Multiplied(invV);
        curvatureU = curvatureU.Multiplied(invU * invU);
        curvatureV = curvatureV.Multiplied(invV * invV);
        curvatureUV = curvatureUV.Multiplied(invU * invV);
    }

    /// <summary>
    /// Kerf (decisions 3159, 3169): the Bezier form's values and derivatives, (maxDeriv + 1) rows of (minDeriv + 1)
    /// points of the cache's point width, in the layout the Taylor form's evaluation gives (derivatives past a degree
    /// are 0). Only the orders k along and l across with k + l &lt;= max(maxDeriv, minDeriv) are computed, the rest set
    /// to 0: for a non-rational patch the Taylor form's evaluation leaves them so too, and for a rational one the
    /// quotient's derivatives of total order up to that only read the numerator's and the weight's of the same orders
    /// (D1 and D2 read no other). Along the larger degree from block (k, l) (<see cref="EnsureBlocks"/>); across from
    /// the row it leaves, or, on a Bezier span across, from the differences of the row of block (k, 0). Derivatives
    /// are in the cache's local parameters s in [-1, 1].
    /// </summary>
    private void BezierPolynomials(double maxParam, double minParam, int maxDeriv, int minDeriv, Span<double> resultArray)
    {
        int order = Max(maxDeriv, minDeriv);
        EnsureBlocks(order);
        int maxDegree = Max(_paramsU.Degree, _paramsV.Degree);
        int minDegree = Min(_paramsU.Degree, _paramsV.Degree);
        int dimension = _isRational ? 4 : 3;
        int cacheCols = _polesWeights.RowLength();
        maxParam += _maxShift;
        minParam += _minShift;
        double maxT = 0.5 + 0.5 * maxParam, maxQ = 0.5 - 0.5 * maxParam;
        double minT = 0.5 + 0.5 * minParam, minQ = 0.5 - 0.5 * minParam;
        Span<double> row = stackalloc double[cacheCols];
        KeptRows? kept = _keptRows;
        if (kept is null || kept.At != maxParam)
        {
            kept = null;
            if (maxParam == _rowsLastAt)
            {
                _keptRows = kept = new KeptRows(maxParam, order > 1 ? 7 : 4, cacheCols);
            }
            _rowsLastAt = maxParam;
        }
        int rowStride = (minDeriv + 1) * dimension;
        for (int k = 0; k <= maxDeriv; k++)
        {
            Span<double> result = resultArray.Slice(k * rowStride, rowStride);
            if (k > maxDegree)
            {
                result.Clear();
                continue;
            }
            int m = maxDegree - k;
            int count = minDegree + 1;
            for (int l = 0; l <= minDeriv; l++)
            {
                Span<double> point = result.Slice(l * dimension, dimension);
                if (k + l > order || l > minDegree)
                {
                    point.Clear();
                    continue;
                }
                if (_acrossByRows)
                {
                    if (l == 0)
                    {
                        ReadOnlySpan<double> source = k == 0 ? _polesWeights.AsSpan() : _blocks.AsSpan(_blockAt![3 * k]);
                        Row(kept, 3 * k, maxT, maxQ, m, source, row);
                    }
                    else
                    {
                        // in place: each difference reads the pole after it, not yet overwritten
                        global::Kerf.Engine.Geometry.Splines.BernsteinForm.Differences(row, count, dimension, 0.5 * (count - 1), row);
                        count--;
                    }
                }
                else
                {
                    count = minDegree + 1 - l;
                    ReadOnlySpan<double> source = k + l == 0 ? _polesWeights.AsSpan() : _blocks.AsSpan(_blockAt![3 * k + l]);
                    Row(kept, 3 * k + l, maxT, maxQ, m, source, row[..(count * dimension)]);
                }
                // Kerf (decision 3164): Horner in t / (1 - t) across, the binomials taken on the fly
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.EvaluateWithBinomials(minT, minQ, count - 1, row, dimension, 1.0, point);
            }
        }
    }

    //=================================================================================================

    // Kerf (decision 84208): the row of a block at the parameter along the larger degree, from the rows kept there if it is
    // among them
    private void Row(KeptRows? kept, int block, double t, double q, int degree, ReadOnlySpan<double> source, Span<double> row)
    {
        int at = block * _polesWeights.RowLength();
        if (kept is not null && (Volatile.Read(ref kept.Held) >> block & 1) != 0)
        {
            kept.Rows.AsSpan(at, row.Length).CopyTo(row);
            return;
        }
        s_rowsEvaluated++;
        global::Kerf.Engine.Geometry.Splines.BernsteinForm.Evaluate(t, q, degree, source, row.Length, row);
        if (kept is not null && block < kept.Blocks)
        {
            row.CopyTo(kept.Rows.AsSpan(at));
            Interlocked.Or(ref kept.Held, 1 << block);
        }
    }

    //=================================================================================================

    // Computes local UV parameters for D0 evaluation (no derivative scaling needed).
    // BSplSLib uses different convention for span parameters than BSplCLib
    // (Start is in the middle of the span and length is half-span).
    private static (double, double) ToLocalParamsD0(double u,
                                                    double v,
                                                    CacheParams paramsU,
                                                    CacheParams paramsV)
    {
        double newU = paramsU.PeriodicNormalization(u);
        double newV = paramsV.PeriodicNormalization(v);
        double spanLengthU = 0.5 * paramsU.SpanLength;
        double spanStartU = paramsU.SpanStart + spanLengthU;
        double spanLengthV = 0.5 * paramsV.SpanLength;
        double spanStartV = paramsV.SpanStart + spanLengthV;
        return ((newU - spanStartU) / spanLengthU, (newV - spanStartV) / spanLengthV);
    }

    // Computes local UV parameters and inverse span lengths for derivative evaluation.
    // The same inverse values are used for both parameter transformation and derivative scaling
    // to maintain numerical consistency with the original implementation.
    private static (double, double) ToLocalParams(double u,
                                                  double v,
                                                  CacheParams paramsU,
                                                  CacheParams paramsV,
                                                  out double invU,
                                                  out double invV)
    {
        double newU = paramsU.PeriodicNormalization(u);
        double newV = paramsV.PeriodicNormalization(v);
        double spanLengthU = 0.5 * paramsU.SpanLength;
        double spanStartU = paramsU.SpanStart + spanLengthU;
        double spanLengthV = 0.5 * paramsV.SpanLength;
        double spanStartV = paramsV.SpanStart + spanLengthV;
        // Compute inverses once and reuse for both parameter transformation and derivative scaling
        // to maintain numerical consistency with the original implementation
        invU = 1.0 / spanLengthU;
        invV = 1.0 / spanLengthV;
        return ((newU - spanStartU) * invU, (newV - spanStartV) * invV);
    }

    // Evaluates the polynomials and their derivatives up to (theUDerivMax, theVDerivMax) at the local parameters
    // into theResultArray.
    private static void EvaluatePolynomials(NCollection_Array2<double> polesWeights,
                                            CacheParams paramsU,
                                            CacheParams paramsV,
                                            bool isRational,
                                            double localU,
                                            double localV,
                                            int uDerivMax,
                                            int vDerivMax,
                                            Span<double> resultArray,
                                            SurfaceCache? bezier = null)
    {
        ReadOnlySpan<double> polesArray = polesWeights.AsSpan();
        int dimension = isRational ? 4 : 3;
        int cacheCols = polesWeights.RowLength();

        bool isMaxU = (paramsU.Degree > paramsV.Degree);
        var (minParam, maxParam) = isMaxU ? (localV, localU) : (localU, localV);

        // Determine derivatives to calculate along each direction
        int maxDeriv = isMaxU ? uDerivMax : vDerivMax;
        int minDeriv = isMaxU ? vDerivMax : uDerivMax;

        // Stride between rows in the result array (corresponds to one step in MaxParam direction)
        // For full grid (required by RationalDerivative), stride is (aMinDeriv + 1) points.
        int rowStride = (minDeriv + 1) * dimension;

        if (bezier is not null)
        {
            // Kerf (decisions 3159, 3169): the Bezier form, along the larger degree, then across each row
            bezier.BezierPolynomials(maxParam, minParam, maxDeriv, minDeriv, resultArray);
        }
        else
        {
            // Transient coefficients array size:
            // (aMaxDeriv + 1) * CacheCols  for the first evaluation (along max degree parameter)
            // (aMinDeriv + 1) * Dimension for the second evaluation (along min degree parameter)
            int transientSize = Max((maxDeriv + 1) * cacheCols, (minDeriv + 1) * dimension);
            Span<double> transientCoeffs = transientSize <= 128 ? stackalloc double[128] : new double[transientSize];

            // Calculate intermediate values and derivatives of bivariate polynomial along variable with
            // maximal degree
            global::Kerf.Engine.Numerics.Polynomials.PLib.EvalPolynomial(maxParam,
                                maxDeriv,
                                isMaxU ? paramsU.Degree : paramsV.Degree,
                                cacheCols,
                                polesArray,
                                transientCoeffs);

            // Block 0: Evaluate derivatives along variable with minimal degree for D0_max
            // Produces (0,0), (0,1)...(0, aMinDeriv)
            // Writes to offset 0
            global::Kerf.Engine.Numerics.Polynomials.PLib.EvalPolynomial(minParam,
                                minDeriv,
                                isMaxU ? paramsV.Degree : paramsU.Degree,
                                dimension,
                                transientCoeffs,
                                resultArray);

            if (maxDeriv > 0)
            {
                // Block 1: Evaluate derivatives along variable with minimal degree for D1_max
                // Writes to offset aRowStride (start of second row)
                // If Rational, we need full row (up to aMinDeriv).
                // If Not Rational, we can optimize: we strictly need (1,0) and (1,1).
                // D1Local calls with (1,1) -> aMinDeriv=1. We need up to 1.
                // D2Local calls with (2,2) -> aMinDeriv=2. We need up to 1 for mixed D2.
                // So usually min(aMinDeriv, 1) is sufficient for non-rational.
                int deriv = isRational ? minDeriv : Min(minDeriv, 1);

                if (uDerivMax == 1 && vDerivMax == 1)
                {
                    // Kerf (decision 3089): the first derivatives alone never read the mixed (1,1) derivative, so this row's value
                    // is all D1 needs; the value is the same recurrence, to the bit, with or without the derivative beside it
                    global::Kerf.Engine.Numerics.Polynomials.PLib.NoDerivativeEvalPolynomial(minParam,
                                                    isMaxU ? paramsV.Degree : paramsU.Degree,
                                                    dimension,
                                                    (isMaxU ? paramsV.Degree : paramsU.Degree) * dimension,
                                                    transientCoeffs[cacheCols..],
                                                    resultArray[rowStride..]);
                }
                else
                {
                    global::Kerf.Engine.Numerics.Polynomials.PLib.EvalPolynomial(minParam,
                                        deriv,
                                        isMaxU ? paramsV.Degree : paramsU.Degree,
                                        dimension,
                                        transientCoeffs[cacheCols..],
                                        resultArray[rowStride..]);
                }

                if (maxDeriv > 1)
                {
                    // Block 2: Evaluate derivatives along variable with minimal degree for D2_max
                    // Writes to offset 2 * aRowStride (start of third row)
                    // If Rational, full row.
                    // If Not Rational, we only need (2,0) for standard D2.
                    int deriv2 = isRational ? minDeriv : 0;

                    if (deriv2 == 0)
                    {
                        global::Kerf.Engine.Numerics.Polynomials.PLib.NoDerivativeEvalPolynomial(minParam,
                                                        isMaxU ? paramsV.Degree : paramsU.Degree,
                                                        dimension,
                                                        (isMaxU ? paramsV.Degree : paramsU.Degree)
                                                          * dimension,
                                                        transientCoeffs[(cacheCols << 1)..],
                                                        resultArray[(rowStride << 1)..]);
                    }
                    else
                    {
                        global::Kerf.Engine.Numerics.Polynomials.PLib.EvalPolynomial(minParam,
                                            deriv2,
                                            isMaxU ? paramsV.Degree : paramsU.Degree,
                                            dimension,
                                            transientCoeffs[(cacheCols << 1)..],
                                            resultArray[(rowStride << 1)..]);
                    }
                }
            }
        }

        if (isRational && uDerivMax == 1 && vDerivMax == 1)
        {
            // Kerf (decision 3089): D1's point and two tangents, as RationalDerivative's general loop works them out, without
            // the mixed derivative it works out beside them and D1 never reads (the (1,1) slots are left as they are)
            SurfaceBSplSLib.RationalFirstDerivatives(resultArray);
            return;
        }

        if (isRational)
        {
            // RationalDerivative is NOT safe for in-place operation because it reads 4-component data
            // and writes 3-component data to potentially overlapping memory locations.
            // We need a separate temporary storage for the output (at most 3 x 3 x 3 = 27 values here).
            int resultSize = (uDerivMax + 1) * (vDerivMax + 1) * 3;
            Span<double> tempStorage = stackalloc double[resultSize];

            if (isMaxU)
            {
                SurfaceBSplSLib.RationalDerivative(uDerivMax,
                                            vDerivMax,
                                            uDerivMax,
                                            vDerivMax,
                                            resultArray,
                                            tempStorage);
            }
            else
            {
                // If V is max degree, our result array is V-major (transposed relative to what
                // RationalDerivative expects) We swap U/V arguments to trick RationalDerivative into
                // processing it correctly.
                SurfaceBSplSLib.RationalDerivative(vDerivMax,
                                            uDerivMax,
                                            vDerivMax,
                                            uDerivMax,
                                            resultArray,
                                            tempStorage);
            }

            // Copy results back to the output array
            for (int i = 0; i < resultSize; ++i)
            {
                resultArray[i] = tempStorage[i];
            }
        }
    }
}
