// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineCurve.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineCurve.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a 3D B-spline curve (Geom_BSplineCurve): the curve is segmented to the range, sampled
/// span by span with a deflection estimate, and the result reduced by the poles' convex hull.
/// </summary>
internal sealed class BSplineCurveBounds : CurveBounds.ICurveEvaluator
{
    private readonly BSplineCurve3D _geom;

    public BSplineCurveBounds(BSplineCurve3D curve)
    {
        _geom = curve;
    }

    public BSplineCurve3D Geometry() => _geom;

    Curve3D? CurveBounds.ICurveEvaluator.CurveGeometry() => _geom;

    /// <summary>Compute bounding box for full curve.</summary>
    public Box Box(double tol) => Box(_geom.FirstParameter, _geom.LastParameter, tol);

    /// <summary>Compute bounding box for arc [theU1, theU2].</summary>
    public Box Box(double u1, double u2, double tol)
    {
        if (!_geom.IsPeriodic && (u1 < _geom.FirstParameter || u2 > _geom.LastParameter))
        {
            // Kerf (decision 2683): a range past a non-periodic curve's knots is the curve continued there: the part
            // inside them bounded as before, each end's continuation by its own poles. OCCT clamps the range to the knots,
            // dropping the part past them, and clips the box to the whole curve's poles, which don't hold it
            BSplineCurve3D g = _geom;
            if (PastTheKnots(u1, u2, tol, g.FirstParameter, g.LastParameter, (a, b) => Box(a, b, 0), g.Degree, g.KnotSequence,
                                g.ControlPointCount, i => (g.Pole(i + 1), g.IsRational ? g.Weight(i + 1) : 1)) is { } past)
            {
                return past;
            }
            // Every overhang on its knot (decision 2685): bounded as OCCT bounds the range, below
        }

        const double weakness = 1.5;
        BSplineCurve3D curve = _geom;
        double aU1 = u1;
        double aU2 = u2;

        if (Math.Abs(curve.FirstParameter - aU1) > global::Kerf.Engine.Foundation.Precision.Parametric(tol)
            || Math.Abs(curve.LastParameter - aU2) > global::Kerf.Engine.Foundation.Precision.Parametric(tol))
        {
            Geometry3D geometry = curve.Copy();
            BSplineCurve3D segmentedCurve = (BSplineCurve3D)geometry;
            if (segmentedCurve.IsPeriodic)
            {
                global::Kerf.Engine.Geometry.ElCLib.AdjustPeriodic(segmentedCurve.FirstParameter,
                                      segmentedCurve.LastParameter,
                                      global::Kerf.Engine.Foundation.Precision.PConfusion(),
                                      ref aU1,
                                      ref aU2);
            }
            else
            {
                if (segmentedCurve.FirstParameter > aU1)
                {
                    aU1 = segmentedCurve.FirstParameter;
                }
                if (segmentedCurve.LastParameter < aU2)
                {
                    aU2 = segmentedCurve.LastParameter;
                }
            }

            double segmentTol = 2.0 * global::Kerf.Engine.Foundation.Precision.PConfusion();
            if (segmentedCurve.IsPeriodic)
            {
                double period = segmentedCurve.LastParameter - segmentedCurve.FirstParameter;
                double directDiff = Math.Abs(aU2 - aU1);
                double crossPeriodDiff1 = Math.Abs(aU2 - period - aU1);
                double crossPeriodDiff2 = Math.Abs(aU1 - period - aU2);
                double minDiff = Min(directDiff, Min(crossPeriodDiff1, crossPeriodDiff2));
                if (minDiff < segmentTol)
                {
                    // OCCT: aMinDiff is 0 when U2 ends a whole period from U1 to the last bit (U2 = Last - an ulp);
                    // Segment with a tolerance of 0 then leaves a pole unwritten, which OCCT reads uninitialised and
                    // the port reads as 0 (occt-issues.md).
                    segmentTol = minDiff * 0.01;
                }
            }
            else if (Math.Abs(aU2 - aU1) < segmentTol)
            {
                segmentTol = Math.Abs(aU2 - aU1) * 0.01;
            }
            segmentedCurve.Segment(aU1, aU2, segmentTol);
            curve = segmentedCurve;
        }

        Box sampledBox = new();
        int knotFirst = curve.FirstUKnotIndex();
        int knotLast = curve.LastUKnotIndex();
        int degree = curve.Degree;
        NCollection_Array1<double> knots = curve.InternalKnots();
        CurveAdaptor gaCurve = new(curve);
        double maxDeflection = 0.0;
        double first = knots[knotFirst];
        for (int knot = knotFirst + 1; knot <= knotLast; ++knot)
        {
            double last = knots[knot];
            maxDeflection = Max(SplineHelpers.FillBox(ref sampledBox, gaCurve, first, last, degree),
                                 maxDeflection);
            first = last;
        }

        Box box = new();
        if (!sampledBox.IsVoid)
        {
            sampledBox.Enlarge(weakness * maxDeflection);
            // The poles of the whole curve, as OCCT does, also when the curve was segmented.
            SplineHelpers.ReduceSplineBox(_geom.InternalPoles(), sampledBox, ref box);
            box.Enlarge(tol);
        }
        return box;
    }

    /// <summary>
    /// The box of [<paramref name="u1"/>, <paramref name="u2"/>] past a non-periodic curve's knots [first, last] (decisions
    /// 2683 and 2685): <paramref name="inside"/>'s box of the part inside them, ungrown, with each end's continuation
    /// poles, grown by <paramref name="tol"/>; the whole space where a continued weight isn't positive; null where every
    /// overhang is proved on its knot (<see cref="KnotContinuation.OnTheKnot(double, double, double, in Box, IEnumerable{Point3D}, double)"/>),
    /// for the caller to bound the range as OCCT does.
    /// </summary>
    internal static Box? PastTheKnots(double u1, double u2, double tol, double first, double last, Func<double, double, Box> inside,
                                       int degree, IReadOnlyList<double> flat, int poleCount, Func<int, (Point3D, double)> pole)
    {
        Box box = u2 > first && u1 < last ? inside(Math.Max(u1, first), Math.Min(u2, last)) : new Box();
        if (KnotContinuation.CurvePoles(degree, flat, poleCount, pole, u1, u2) is not { } ends)
        {
            box.Open(BoxSides.Whole, BoxOpening.Fallback("a continuation past its knots through a zero of its weight, which no finite box holds"));
            return box;
        }
        // Each end on its knot where its overhang is proved to be rounding the growth holds (decision 2685)
        if (ends.TrueForAll(e => KnotContinuation.OnTheKnot(e.Part.A < first ? first : last, e.Part.A < first ? u2 : u1,
                                                            e.Part.A < first ? first - u1 : u2 - last, box, e.Poles, tol)))
        {
            return null;
        }
        foreach (var (_, poles) in ends)
        {
            foreach (Point3D p in poles)
            {
                box.Add(p);
            }
        }
        box.Enlarge(tol);
        return box;
    }


    /// <summary>Compute precise bounding box using numerical optimization.</summary>
    public Box BoxOptimal(double u1, double u2, double tol)
    {
        CurveAdaptor gaCurve = new(_geom);
        return SplineHelpers.CurveBoxOptimal(gaCurve, u1, u2, tol);
    }
}
