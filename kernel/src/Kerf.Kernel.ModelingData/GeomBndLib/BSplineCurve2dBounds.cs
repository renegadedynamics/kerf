// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineCurve2d.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineCurve2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a 2D B-spline curve (Geom2d_BSplineCurve): the poles of the curve, segmented to the
/// range when it is a strict sub-range.
/// </summary>
internal sealed class BSplineCurve2dBounds : Curve2dBounds.ICurve2dEvaluator
{
    private readonly BSplineCurve2D _geom;

    public BSplineCurve2dBounds(BSplineCurve2D curve)
    {
        _geom = curve;
    }

    public BSplineCurve2D Geometry() => _geom;

    Curve2D? Curve2dBounds.ICurve2dEvaluator.CurveGeometry() => _geom;

    /// <summary>Compute bounding box for full curve.</summary>
    public Box2d Box(double tol) => Box(_geom.FirstParameter, _geom.LastParameter, tol);

    /// <summary>Kerf (decision 2857): as <see cref="Box(double, double, double)"/>, and whether the box is proved to hold the
    /// arc: always, the curve cut to the arc, whose poles' hull holds it.</summary>
    public Box2d Box(double u1, double u2, double tol, out bool proved)
    {
        proved = true;
        return Box(u1, u2, tol);
    }

    /// <summary>Compute bounding box for arc [theU1, theU2].</summary>
    public Box2d Box(double u1, double u2, double tol)
    {
        if (!_geom.IsPeriodic && (u1 < _geom.FirstParameter || u2 > _geom.LastParameter))
        {
            // Kerf (decision 2683): a range past a non-periodic curve's knots is the curve continued there: the part
            // inside them bounded as before, each end's continuation by its own poles, so the box is still proved. OCCT
            // clamps the range to the knots, dropping the part past them
            BSplineCurve2D g = _geom;
            if (PastTheKnots(u1, u2, tol, g.FirstParameter, g.LastParameter, (a, b) => Box(a, b, 0), g.Degree, g.KnotSequence,
                                g.ControlPointCount, i => (g.Pole(i + 1), g.IsRational ? g.Weight(i + 1) : 1)) is { } past)
            {
                return past;
            }
            // Every overhang on its knot (decision 2685): bounded as OCCT bounds the range, below
        }

        BSplineCurve2D curve = _geom;
        double aU1 = curve.FirstParameter;
        double aU2 = curve.LastParameter;
        double trim1 = Max(u1, aU1);
        double trim2 = Min(u2, aU2);
        if (trim2 < trim1)
        {
            trim1 = aU1;
            trim2 = aU2;
        }
        double eps = global::Kerf.Engine.Foundation.Precision.PConfusion();
        if (curve.IsPeriodic)
        {
            // An arc past the first period is taken as it is. OCCT trims it to the period, which loses part of the curve
            // and so part of a face bounded by it: the area of OCCT #1685 (decision 1785)
            trim1 = u1;
            trim2 = u2;
            if (trim2 - trim1 >= aU2 - aU1 - eps)
            {
                trim1 = aU1;
                trim2 = aU2;
            }
            else
            {
                global::Kerf.Engine.Geometry.ElCLib.AdjustPeriodic(aU1, aU2, eps, ref trim1, ref trim2);
            }
        }

        bool kept = false;
        if (Math.Abs(aU1 - trim1) > eps || Math.Abs(aU2 - trim2) > eps)
        {
            // A frozen curve keeps the boxes of its arcs, as the same arc is bounded many times (Kerf)
            if (curve.IsFrozen)
            {
                Box2d? known = curve.KeptArcBox(trim1, trim2);
                if (known is Box2d k)
                {
                    k.Enlarge(tol);
                    return k;
                }
                kept = true;
            }
            Geometry2D copy = curve.Copy();
            curve = (BSplineCurve2D)copy;
            curve.Segment(trim1, trim2);
        }

        Box2d box = new();
        for (int idx = 1; idx <= curve.ControlPointCount; ++idx)
        {
            box.Add(curve.Pole(idx));
        }
        if (kept)
        {
            _geom.KeepArcBox(trim1, trim2, box);
        }
        box.Enlarge(tol);
        return box;
    }

    /// <summary>As <see cref="BSplineCurveBounds.PastTheKnots"/>, in 2D.</summary>
    internal static Box2d? PastTheKnots(double u1, double u2, double tol, double first, double last, Func<double, double, Box2d> inside,
                                       int degree, IReadOnlyList<double> flat, int poleCount, Func<int, (Point2D, double)> pole)
    {
        Box2d box = u2 > first && u1 < last ? inside(Math.Max(u1, first), Math.Min(u2, last)) : new Box2d();
        if (KnotContinuation.CurvePoles(degree, flat, poleCount, pole, u1, u2) is not { } ends)
        {
            box.Open(BoxSides.Whole, BoxOpening.Fallback("a continuation past its knots through a zero of its weight, which no finite box holds"));
            return box;
        }
        // Each end on its knot where its overhang is proved to be rounding the growth holds (decision 2686); grown by nothing,
        // where it is rounding both in the parameter and in UV, every reader of such a box widening it by far more
        // (KnotContinuation.OnTheKnotUngrown)
        if (!(tol > 0) && ends.TrueForAll(e => KnotContinuation.OnTheKnotUngrown(e.Part.A < first ? first : last, e.Part.A < first ? u2 : u1,
                                                                             e.Part.A < first ? first - u1 : u2 - last, box, e.Poles)))
        {
            return null;
        }
        if (ends.TrueForAll(e => KnotContinuation.OnTheKnot(e.Part.A < first ? first : last, e.Part.A < first ? u2 : u1,
                                                            e.Part.A < first ? first - u1 : u2 - last, box, e.Poles, tol)))
        {
            return null;
        }
        foreach (var (_, poles) in ends)
        {
            foreach (Point2D p in poles)
            {
                box.Add(p);
            }
        }
        box.Enlarge(tol);
        return box;
    }


    /// <summary>Compute precise bounding box using numerical optimization.</summary>
    public Box2d BoxOptimal(double u1, double u2, double tol)
    {
        CurveAdaptor2D gaCurve = new(_geom);
        return SplineHelpers.CurveBoxOptimal(gaCurve, u1, u2, tol);
    }
}
