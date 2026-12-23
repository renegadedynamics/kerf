// Port of: src/FoundationClasses/TKMath/BSplCLib/BSplCLib_CacheParams.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry.Splines;

/// <summary>
/// The parametrisation of a B-spline curve or surface in one direction (U or V) and the current span, for the
/// caches (<see cref="Cache"/>, BSplSLib_Cache).
/// </summary>
/// <remarks>
/// A non-copyable struct in OCCT, so a class here. The span data changes as the cache moves from span to span;
/// only Kerf's caches change it.
/// </remarks>
internal sealed class CacheParams
{
    /// <summary>Degree of the Bezier or B-spline.</summary>
    public readonly int Degree;

    /// <summary>True if the B-spline is periodic.</summary>
    public readonly bool IsPeriodic;

    /// <summary>First valid parameter.</summary>
    public readonly double FirstParameter;

    /// <summary>Last valid parameter.</summary>
    public readonly double LastParameter;

    /// <summary>Minimal index of a span.</summary>
    public readonly int SpanIndexMin;

    /// <summary>Maximal index of a span.</summary>
    public readonly int SpanIndexMax;

    /// <summary>Parameter of the first point of the span.</summary>
    public double SpanStart { get; internal set; }

    /// <summary>Length of the span.</summary>
    public double SpanLength { get; internal set; }

    /// <summary>Index of the span.</summary>
    public int SpanIndex { get; internal set; }

    /// <summary>Prepares the data for caching on the B-spline (or Bezier) of the given degree and flat knots.</summary>
    public CacheParams(int degree, bool periodic, NCollection_Array1<double> flatKnots)
    {
        Degree = degree;
        IsPeriodic = periodic;
        FirstParameter = flatKnots.Value(flatKnots.Lower() + degree);
        LastParameter = flatKnots.Value(flatKnots.Upper() - degree);
        SpanIndexMin = flatKnots.Lower() + degree;
        SpanIndexMax = flatKnots.Upper() - degree - 1;
        SpanStart = 0.0;
        SpanLength = 0.0;
        SpanIndex = 0;
    }

    /// <summary>Brings the parameter into the period of a periodic B-spline.</summary>
    /// <remarks>
    /// Kerf (decision 83104): never past either end of the period. OCCT's sum can round to just below the first knot or just
    /// above the last, where the span is looked for with the parameter brought round once more: the span at the other end of
    /// the period was then evaluated there, far off the curve.
    /// </remarks>
    public double PeriodicNormalization(double parameter)
    {
        if (IsPeriodic)
        {
            double period = LastParameter - FirstParameter;
            if (parameter < FirstParameter)
            {
                double scale = Math.Truncate((FirstParameter - parameter) / period);
                return Math.Clamp(parameter + period * (scale + 1.0), FirstParameter, LastParameter);
            }
            if (parameter > LastParameter)
            {
                double scale = Math.Truncate((parameter - LastParameter) / period);
                return Math.Clamp(parameter - period * (scale + 1.0), FirstParameter, LastParameter);
            }
        }
        return parameter;
    }

    /// <summary>
    /// Kerf (decision 83103): the parameter as <see cref="ElCLib.InPeriod"/> brings it into [first, last], which is how a
    /// B-spline is evaluated on a span given to it; never past the last knot, as rounding can leave it, since the span a
    /// Locate then finds is the first's. A parameter already within isn't touched.
    /// </summary>
    internal static double Within(double parameter, double first, double last) =>
        parameter < first || parameter > last ? Math.Min(last, global::Kerf.Engine.Geometry.ElCLib.InPeriod(parameter, first, last)) : parameter;

    /// <summary>
    /// Kerf (decision 3168): true if the parameter lies outside the cached span's [start, end], which, the cache being
    /// valid for it, only an end span of a non-periodic B-spline or a Bezier asked for a parameter off its domain does
    /// (a periodic parameter is brought into the period, so it is never off).
    /// </summary>
    public bool IsOffSpan(double parameter)
    {
        double delta = parameter - SpanStart;
        return !IsPeriodic && (delta < 0.0 || delta > SpanLength);
    }

    /// <summary>True if the cached span is the one for the parameter.</summary>
    public bool IsCacheValid(double parameter)
    {
        double newParam = PeriodicNormalization(parameter);
        double delta = newParam - SpanStart;
        if ((delta < 0.0 && SpanIndex != SpanIndexMin)
            || (delta >= SpanLength && SpanIndex != SpanIndexMax))
        {
            return false;
        }

        if (SpanIndex == SpanIndexMax)
            return true;

        // from BSplCLib::LocateParameter() check hitting of the next knot
        // within double floating point precision
        double eps = Epsilon(Min(Math.Abs(LastParameter), Math.Abs(newParam)));
        double deltaToNext = Math.Abs(delta - SpanLength);
        return deltaToNext > eps; // next knot should be used instead
    }

    /// <summary>Finds the span of the parameter, which is replaced by its value in the knots' range.</summary>
    internal void LocateParameter(ref double parameter, NCollection_Array1<double> flatKnots)
    {
        int spanIndex = Locate(ref parameter, flatKnots);
        SpanIndex = spanIndex;
        SpanStart = flatKnots.Value(SpanIndex);
        SpanLength = flatKnots.Value(SpanIndex + 1) - SpanStart;
    }

    /// <summary>
    /// Kerf: the span <see cref="LocateParameter"/> would choose for <paramref name="parameter"/>, normalized first for a
    /// periodic spline as a cache's <c>BuildCache</c> does, without moving this one's span: a cache built for that span
    /// holds the same coefficients whichever parameter in it built it (decision 3069).
    /// </summary>
    internal int SpanIndexOf(double parameter, NCollection_Array1<double> flatKnots)
    {
        double normalized = PeriodicNormalization(parameter);
        return Locate(ref normalized, flatKnots);
    }

    private int Locate(ref double parameter, NCollection_Array1<double> flatKnots)
    {
        int spanIndex = 0;
        global::Kerf.Engine.Geometry.Splines.BSplCLib.LocateParameter(Degree,
                                 flatKnots,
                                 global::Kerf.Engine.Geometry.Splines.BSplCLib.NoMults(),
                                 parameter,
                                 IsPeriodic,
                                 ref spanIndex,
                                 out parameter);
        return spanIndex;
    }
}
