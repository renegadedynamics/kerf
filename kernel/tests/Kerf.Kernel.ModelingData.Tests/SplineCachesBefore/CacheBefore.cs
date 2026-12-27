// Kerf: a copy, for the tests only, of BSplCLib/Cache.cs as it was before decisions 84207 and 84208.
// Port of: src/FoundationClasses/TKMath/BSplCLib/BSplCLib_Cache.hxx
// Port of: src/FoundationClasses/TKMath/BSplCLib/BSplCLib_Cache.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Splines;

/// <summary>
/// A cache of the polynomial coefficients of one span of a Bezier or B-spline curve (2D or 3D), for fast
/// evaluation. The data must be rebuilt (<see cref="BuildCache(double, NCollection_Array1{double}, NCollection_Array1{Point3D}, NCollection_Array1{double}?)"/>)
/// when going from span to span (<see cref="IsCacheValid"/>).
/// </summary>
/// <remarks>
/// Mutable: BuildCache changes it. OCCT keeps the coefficients in a 128-element member buffer; the port allocates
/// a (Degree + 1) x row-length array once, in the constructor. Evaluation allocates nothing.
/// </remarks>
internal class CacheBefore : Transient
{
    private readonly bool _isRational;          //!< identifies the rationality of Bezier/B-spline curve
    private readonly CacheParams _params; //!< cache parameters
    private readonly int _rowLength;            //!< number of columns in the cache array
    // Poles and weights of the cache, (Degree + 1) rows of x y [z] [w]
    // (for 2D curves: no z component; for non-rational curves: no weight)
    private readonly NCollection_Array2<double> _polesWeights;
    // Kerf (decisions 3159, 3162): where a span may take the stable path (BSplCLib.MayBeStable), the poles of its
    // first to third derivatives in Bernstein form (order r: Degree + 1 - r rows of _rowLength, after order r - 1's),
    // used while _bezier says the cached span is in Bezier form (_polesWeights then holds its Bezier poles,
    // homogeneous for a rational curve, not Taylor coefficients)
    private readonly double[]? _derivativePoles;
    // Kerf (decision 3169): the span's exact local de Boor poles (Degree + 1 rows of _rowLength) and its 2 · Degree
    // local knots, from which order r's poles are built on the first evaluation that needs them (_orders: the orders
    // built since the span was cached)
    private readonly double[]? _exact;
    // the span's conversion coefficients (BernsteinForm.ConversionCoefficients), computed with order 1, shared by all
    private readonly double[]? _coefficients;
    private int _orders;
    private bool _coefficientsReady;
    private bool _bezier;

    /// <summary>
    /// Prepares the cache for a 2D curve of the given degree and flat knots (knots with repetitions); the poles
    /// only distinguish this constructor from the 3D one.
    /// </summary>
    public CacheBefore(int degree, bool periodic, NCollection_Array1<double> flatKnots,
                          NCollection_Array1<Point2D> poles2d, NCollection_Array1<double>? weights = null)
    {
        _ = poles2d;
        _isRational = weights != null;
        _params = new CacheParams(degree, periodic, flatKnots);
        _rowLength = _isRational ? 3 : 2;
        _polesWeights = new NCollection_Array2<double>(1, _params.Degree + 1, 1, _rowLength);
        _derivativePoles = global::Kerf.Engine.Geometry.Splines.BSplCLib.MayBeStable(degree, _isRational) ? new double[3 * (degree + 1) * _rowLength] : null;
        _exact = _derivativePoles is not null ? new double[(degree + 1) * _rowLength + 2 * degree] : null;
        _coefficients = _derivativePoles is not null ? new double[global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficientCount(degree)] : null;
    }

    /// <summary>
    /// Prepares the cache for a 3D curve of the given degree and flat knots (knots with repetitions); the poles
    /// only distinguish this constructor from the 2D one.
    /// </summary>
    public CacheBefore(int degree, bool periodic, NCollection_Array1<double> flatKnots,
                          NCollection_Array1<Point3D> poles, NCollection_Array1<double>? weights = null)
    {
        _ = poles;
        _isRational = weights != null;
        _params = new CacheParams(degree, periodic, flatKnots);
        _rowLength = _isRational ? 4 : 3;
        _polesWeights = new NCollection_Array2<double>(1, _params.Degree + 1, 1, _rowLength);
        _derivativePoles = global::Kerf.Engine.Geometry.Splines.BSplCLib.MayBeStable(degree, _isRational) ? new double[3 * (degree + 1) * _rowLength] : null;
        _exact = _derivativePoles is not null ? new double[(degree + 1) * _rowLength + 2 * degree] : null;
        _coefficients = _derivativePoles is not null ? new double[global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficientCount(degree)] : null;
    }

    /// <summary>True if the cached span is the one for the parameter (a flat-knot parameter).</summary>
    public bool IsCacheValid(double parameter)
    {
        return _params.IsCacheValid(parameter);
    }

    /// <summary>
    /// Kerf (decision 3168): true if the cached span is in Bernstein form (the stable path) and the parameter lies
    /// outside it. Outside [0, 1] the Bernstein form's terms alternate in sign and lose up to 30 times OCCT's Taylor
    /// form there, so the adaptors evaluate such a parameter by the curve itself (its stable direct path). False at
    /// once on OCCT's path (the Taylor form, which extrapolates smoothly).
    /// </summary>
    public bool ExtrapolatesBernstein(double parameter)
    {
        return _bezier && _params.IsOffSpan(parameter);
    }

    /// <summary>Recomputes the cache for the span of <paramref name="parameter"/> of a 2D curve, without checking whether it is valid.</summary>
    internal void BuildCache(double parameter, NCollection_Array1<double> flatKnots,
                             NCollection_Array1<Point2D> poles2d, NCollection_Array1<double>? weights)
    {
        // Normalize theParameter for periodical B-splines
        double newParam = _params.PeriodicNormalization(parameter);
        _params.LocateParameter(ref newParam, flatKnots);

        // Calculate new cache data
        _bezier = global::Kerf.Engine.Geometry.Splines.BSplCLib.BuildCache(_params.SpanStart,
                            _params.SpanLength,
                            _params.IsPeriodic,
                            _params.Degree,
                            _params.SpanIndex,
                            flatKnots,
                            poles2d,
                            weights,
                            _polesWeights,
                            _derivativePoles is not null,
                            _exact);
        if (_bezier)
        {
            StartBernstein();
        }
    }

    /// <summary>Recomputes the cache for the span of <paramref name="parameter"/> of a 3D curve, without checking whether it is valid.</summary>
    internal void BuildCache(double parameter, NCollection_Array1<double> flatKnots,
                             NCollection_Array1<Point3D> poles, NCollection_Array1<double>? weights = null)
    {
        // Create list of knots with repetitions and normalize theParameter for periodical B-splines
        double newParam = _params.PeriodicNormalization(parameter);
        _params.LocateParameter(ref newParam, flatKnots);

        // Calculate new cache data
        _bezier = global::Kerf.Engine.Geometry.Splines.BSplCLib.BuildCache(_params.SpanStart,
                            _params.SpanLength,
                            _params.IsPeriodic,
                            _params.Degree,
                            _params.SpanIndex,
                            flatKnots,
                            poles,
                            weights,
                            _polesWeights,
                            _derivativePoles is not null,
                            _exact);
        if (_bezier)
        {
            StartBernstein();
        }
    }

    /// <summary>
    /// Fills <paramref name="derivArray"/> with the derivatives up to <paramref name="derivative"/> at the
    /// parameter: (theDerivative + 1) * (PntDim + 1) values, PntDim being 2 or 3.
    /// </summary>
    protected void CalculateDerivative(double parameter, int derivative, Span<double> derivArray)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        CalculateDerivativeLocal(localParam, derivative, derivArray);
    }

    /// <summary>
    /// Fills <paramref name="derivArray"/> with the derivatives up to <paramref name="derivative"/> (1, 2 or
    /// 3) at the local parameter (Param - SpanStart) / SpanLength.
    /// </summary>
    protected void CalculateDerivativeLocal(double localParam, int derivative, Span<double> derivArray)
    {
        int dimension = _rowLength;

        // Temporary container. The maximal size of this container is defined by:
        //    1) maximal derivative for cache evaluation, which is 3, plus one row for function values,
        //    2) and maximal dimension of the point, which is 3, plus one column for weights.
        Span<double> tmpContainer = stackalloc double[16];

        // When the PLib::RationalDerivative needs to be called, use temporary container
        Span<double> pntDeriv = _isRational ? tmpContainer : derivArray;

        // When the degree of curve is lesser than the requested derivative,
        // nullify array cells corresponding to greater derivatives
        int aDerivative = derivative;
        if (!_isRational && _params.Degree < derivative)
        {
            aDerivative = _params.Degree;
            for (int ind = _params.Degree * dimension; ind < (derivative + 1) * dimension; ind++)
            {
                pntDeriv[ind] = 0.0;
            }
        }

        if (_bezier)
        {
            EnsureDerivativePoles(aDerivative);
            BezierDerivatives(localParam, aDerivative, pntDeriv);
        }
        else
        {
            global::Kerf.Engine.Numerics.Polynomials.PLib.EvalPolynomial(localParam,
                                aDerivative,
                                _params.Degree,
                                dimension,
                                _polesWeights.AsSpan(),
                                pntDeriv);
        }

        // Unnormalize derivatives since those are computed normalized
        // Use division by SpanLength instead of multiplication by precomputed inverse
        // for better numerical stability with very small span lengths
        double factor = 1.0;
        for (int deriv = 1; deriv <= aDerivative; deriv++)
        {
            factor /= _params.SpanLength;
            for (int ind = 0; ind < dimension; ind++)
            {
                pntDeriv[dimension * deriv + ind] *= factor;
            }
        }

        if (_isRational)
        {
            global::Kerf.Engine.Numerics.Polynomials.PLib.RationalDerivative(aDerivative,
                                    aDerivative,
                                    dimension - 1,
                                    pntDeriv,
                                    derivArray);
        }
    }

    /// <summary>
    /// Kerf (decisions 3159, 3169): a span just cached in Bezier form: its poles times their binomials, for
    /// BernsteinForm.Evaluate. Where no local knot interval is more than 3 times the span (most spans: uniform knots,
    /// Bezier spans), the first and second derivatives' poles at once by differences of the Bezier poles, as round 5;
    /// the third there, and every order elsewhere, are built from the exact poles when first needed
    /// (<see cref="EnsureDerivativePoles"/>).
    /// </summary>
    private void StartBernstein()
    {
        int degree = _params.Degree;
        _orders = 0;
        _coefficientsReady = false;
        if (!global::Kerf.Engine.Geometry.Splines.BernsteinForm.NeedsExactDerivatives(degree, _exact.AsSpan((degree + 1) * _rowLength, 2 * degree)))
        {
            // Kerf (decision 3169): no local interval more than 3 times the span: the first and second derivatives'
            // poles by differences of the Bezier poles, at once (round 5's way, O(degree) per order), before the
            // binomials; the third, whose (degree / h)^3 measured up to 2.9 times OCCT's at a ratio of 2.9, from the
            // exact poles when first asked
            ReadOnlySpan<double> source = _polesWeights.AsSpan();
            Span<double> target = _derivativePoles;
            for (int r = 1; r <= Math.Min(2, degree); r++)
            {
                int count = degree + 2 - r; // the poles of order r - 1
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.Differences(source, count, _rowLength, count - 1, target);
                source = target;
                target = target[((count - 1) * _rowLength)..];
            }
            int offset = 0;
            for (int r = 1; r <= Math.Min(2, degree); r++)
            {
                int count = degree + 1 - r;
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.ScaleByBinomials(_derivativePoles.AsSpan(offset), count, _rowLength);
                offset += count * _rowLength;
            }
            _orders = 2;
        }
        global::Kerf.Engine.Geometry.Splines.BernsteinForm.ScaleByBinomials(_polesWeights.AsSpan(), degree + 1, _rowLength);
    }

    /// <summary>
    /// Kerf (decision 3169): the poles of the Bezier form's derivatives up to <paramref name="order"/> (at most 3 and
    /// the degree), in the local parameter, built once per span on the first evaluation that needs them: order r from
    /// the divided differences of the exact de Boor poles, then converted to Bezier form
    /// (<see cref="BernsteinForm.DerivativeFromDeBoor"/>). Differences of the cached Bezier poles lost up to
    /// (degree / h)^r times the rounding on a span of relative length h between longer spans (review 2, B1). A
    /// D0-only use builds none; each order costs one conversion of degree − r. On a span with no local knot interval
    /// past the threshold (<see cref="BernsteinForm.NeedsExactDerivatives"/>), orders 1 and 2 are already built at
    /// cache time by differences of the Bezier poles, and only order 3 comes here.
    /// </summary>
    private void EnsureDerivativePoles(int order)
    {
        int degree = _params.Degree;
        int top = Math.Min(Math.Min(order, 3), degree);
        if (_orders >= top)
        {
            return;
        }
        ReadOnlySpan<double> exact = _exact;
        ReadOnlySpan<double> knots = exact.Slice((degree + 1) * _rowLength, 2 * degree);
        if (!_coefficientsReady)
        {
            global::Kerf.Engine.Geometry.Splines.BernsteinForm.ConversionCoefficients(degree, knots, _coefficients);
            _coefficientsReady = true;
        }
        int size = (degree + 1) * _rowLength;
        int offset = 0;
        for (int r = 1; r <= top; r++)
        {
            int count = degree + 1 - r;
            if (r > _orders)
            {
                // the slot holds degree + 1 rows while it is worked on: the later orders' slots, not built yet, are
                // overwritten (the buffer holds 3 (degree + 1) rows, and order 3's slot starts after 2 degree - 1)
                Span<double> slot = _derivativePoles.AsSpan(offset, size);
                exact[..size].CopyTo(slot);
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.DerivativeFromDeBoor(degree, r, knots, _coefficients, _params.SpanLength, _rowLength, slot);
                global::Kerf.Engine.Geometry.Splines.BernsteinForm.ScaleByBinomials(slot, count, _rowLength);
            }
            offset += count * _rowLength;
        }
        _orders = top;
    }

    /// <summary>
    /// Kerf (decision 3159): the value and the derivatives up to <paramref name="derivative"/> of the cached Bezier
    /// form at the local parameter, row after row of the cache's width, into <paramref name="result"/>, as
    /// PLib.EvalPolynomial gives them from the Taylor form (0 past the degree).
    /// </summary>
    private void BezierDerivatives(double localParam, int derivative, Span<double> result)
    {
        int degree = _params.Degree;
        double q = 1.0 - localParam;
        int offset = 0;
        for (int r = 0; r <= derivative; r++)
        {
            Span<double> row = result.Slice(r * _rowLength, _rowLength);
            if (r > degree)
            {
                row.Clear();
                continue;
            }
            int m = degree - r;
            ReadOnlySpan<double> poles = r == 0 ? _polesWeights.AsSpan() : _derivativePoles.AsSpan(offset);
            if (r > 0)
            {
                offset += (m + 1) * _rowLength;
            }
            global::Kerf.Engine.Geometry.Splines.BernsteinFormBefore.Evaluate(localParam, q, m, poles, _rowLength, row);
        }
    }

    /// <summary>The point of the 2D curve at the parameter.</summary>
    public void D0(double parameter, out Point2D point)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D0Local(localParam, out point);
    }

    /// <summary>The point of the 3D curve at the parameter.</summary>
    public void D0(double parameter, out Point3D point)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D0Local(localParam, out point);
    }

    /// <summary>
    /// The 3D point at the local parameter (Param - SpanStart) / SpanLength, in [0, 1]; skips the periodic
    /// normalization and the local parameter computation.
    /// </summary>
    public void D0Local(double localParam, out Point3D point)
    {
        // theLocalParam is already computed as (param - SpanStart) / SpanLength
        Span<double> aPoint = stackalloc double[4];

        if (_bezier)
        {
            BezierDerivatives(localParam, 0, aPoint);
        }
        else
        {
            global::Kerf.Engine.Numerics.Polynomials.PLib.NoDerivativeEvalPolynomial(localParam,
                                            _params.Degree,
                                            _rowLength,
                                            _params.Degree * _rowLength,
                                            _polesWeights.AsSpan(),
                                            aPoint);
        }

        point = new Point3D(aPoint[0], aPoint[1], aPoint[2]);
        if (_isRational)
        {
            point = new Point3D(point.XYZ().Divided(aPoint[3]));
        }
    }

    /// <summary>The point and first derivative of the 2D curve at the parameter.</summary>
    public void D1(double parameter, out Point2D point, out Vector2D tangent)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D1Local(localParam, out point, out tangent);
    }

    /// <summary>The point and first derivative of the 3D curve at the parameter.</summary>
    public void D1(double parameter, out Point3D point, out Vector3D tangent)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D1Local(localParam, out point, out tangent);
    }

    /// <summary>The 3D point and first derivative at the local parameter (Param - SpanStart) / SpanLength.</summary>
    public void D1Local(double localParam, out Point3D point, out Vector3D tangent)
    {
        Span<double> derivArray = stackalloc double[8];
        CalculateDerivativeLocal(localParam, 1, derivArray);

        int dim = _isRational ? _rowLength - 1 : _rowLength;
        point = new Point3D(derivArray[0], derivArray[1], derivArray[2]);
        tangent = new Vector3D(derivArray[dim], derivArray[dim + 1], derivArray[dim + 2]);
    }

    /// <summary>The point and first two derivatives of the 2D curve at the parameter.</summary>
    public void D2(double parameter, out Point2D point, out Vector2D tangent, out Vector2D curvature)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D2Local(localParam, out point, out tangent, out curvature);
    }

    /// <summary>The point and first two derivatives of the 3D curve at the parameter.</summary>
    public void D2(double parameter, out Point3D point, out Vector3D tangent, out Vector3D curvature)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D2Local(localParam, out point, out tangent, out curvature);
    }

    /// <summary>The 3D point and first two derivatives at the local parameter (Param - SpanStart) / SpanLength.</summary>
    public void D2Local(double localParam, out Point3D point, out Vector3D tangent, out Vector3D curvature)
    {
        Span<double> derivArray = stackalloc double[12];
        CalculateDerivativeLocal(localParam, 2, derivArray);

        int dim = _isRational ? _rowLength - 1 : _rowLength;
        int shift = dim << 1;
        point = new Point3D(derivArray[0], derivArray[1], derivArray[2]);
        tangent = new Vector3D(derivArray[dim], derivArray[dim + 1], derivArray[dim + 2]);
        curvature = new Vector3D(derivArray[shift], derivArray[shift + 1], derivArray[shift + 2]);
    }

    /// <summary>The point and first three derivatives of the 2D curve at the parameter.</summary>
    public void D3(double parameter, out Point2D point, out Vector2D tangent, out Vector2D curvature,
                   out Vector2D torsion)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D3Local(localParam, out point, out tangent, out curvature, out torsion);
    }

    /// <summary>The point and first three derivatives of the 3D curve at the parameter.</summary>
    public void D3(double parameter, out Point3D point, out Vector3D tangent, out Vector3D curvature,
                   out Vector3D torsion)
    {
        double localParam = _params.PeriodicNormalization(parameter);
        localParam = (localParam - _params.SpanStart) / _params.SpanLength;
        D3Local(localParam, out point, out tangent, out curvature, out torsion);
    }

    /// <summary>The 3D point and first three derivatives at the local parameter (Param - SpanStart) / SpanLength.</summary>
    public void D3Local(double localParam, out Point3D point, out Vector3D tangent, out Vector3D curvature,
                        out Vector3D torsion)
    {
        Span<double> derivArray = stackalloc double[16];
        CalculateDerivativeLocal(localParam, 3, derivArray);

        int dim = _isRational ? _rowLength - 1 : _rowLength;
        int shift2 = dim << 1;
        int shift3 = shift2 + dim;
        point = new Point3D(derivArray[0], derivArray[1], derivArray[2]);
        tangent = new Vector3D(derivArray[dim], derivArray[dim + 1], derivArray[dim + 2]);
        curvature = new Vector3D(derivArray[shift2], derivArray[shift2 + 1], derivArray[shift2 + 2]);
        torsion = new Vector3D(derivArray[shift3], derivArray[shift3 + 1], derivArray[shift3 + 2]);
    }

    /// <summary>
    /// The 2D point at the local parameter (Param - SpanStart) / SpanLength, in [0, 1]; skips the periodic
    /// normalization and the local parameter computation.
    /// </summary>
    public void D0Local(double localParam, out Point2D point)
    {
        Span<double> aPoint = stackalloc double[4];

        if (_bezier)
        {
            BezierDerivatives(localParam, 0, aPoint);
        }
        else
        {
            global::Kerf.Engine.Numerics.Polynomials.PLib.NoDerivativeEvalPolynomial(localParam,
                                            _params.Degree,
                                            _rowLength,
                                            _params.Degree * _rowLength,
                                            _polesWeights.AsSpan(),
                                            aPoint);
        }

        point = new Point2D(aPoint[0], aPoint[1]);
        if (_isRational)
        {
            point = new Point2D(point.XY().Divided(aPoint[2]));
        }
    }

    /// <summary>The 2D point and first derivative at the local parameter (Param - SpanStart) / SpanLength.</summary>
    public void D1Local(double localParam, out Point2D point, out Vector2D tangent)
    {
        Span<double> derivArray = stackalloc double[8];
        CalculateDerivativeLocal(localParam, 1, derivArray);

        int dim = _isRational ? _rowLength - 1 : _rowLength;
        point = new Point2D(derivArray[0], derivArray[1]);
        tangent = new Vector2D(derivArray[dim], derivArray[dim + 1]);
    }

    /// <summary>The 2D point and first two derivatives at the local parameter (Param - SpanStart) / SpanLength.</summary>
    public void D2Local(double localParam, out Point2D point, out Vector2D tangent, out Vector2D curvature)
    {
        Span<double> derivArray = stackalloc double[12];
        CalculateDerivativeLocal(localParam, 2, derivArray);

        int dim = _isRational ? _rowLength - 1 : _rowLength;
        int shift = dim << 1;
        point = new Point2D(derivArray[0], derivArray[1]);
        tangent = new Vector2D(derivArray[dim], derivArray[dim + 1]);
        curvature = new Vector2D(derivArray[shift], derivArray[shift + 1]);
    }

    /// <summary>The 2D point and first three derivatives at the local parameter (Param - SpanStart) / SpanLength.</summary>
    public void D3Local(double localParam, out Point2D point, out Vector2D tangent, out Vector2D curvature,
                        out Vector2D torsion)
    {
        Span<double> derivArray = stackalloc double[16];
        CalculateDerivativeLocal(localParam, 3, derivArray);

        int dim = _isRational ? _rowLength - 1 : _rowLength;
        int shift2 = dim << 1;
        int shift3 = shift2 + dim;
        point = new Point2D(derivArray[0], derivArray[1]);
        tangent = new Vector2D(derivArray[dim], derivArray[dim + 1]);
        curvature = new Vector2D(derivArray[shift2], derivArray[shift2 + 1]);
        torsion = new Vector2D(derivArray[shift3], derivArray[shift3 + 1]);
    }
}
