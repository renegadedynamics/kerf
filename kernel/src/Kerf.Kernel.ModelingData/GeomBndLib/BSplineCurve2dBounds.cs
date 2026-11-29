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

    /// <summary>Compute bounding box for arc [theU1, theU2].</summary>
    /// <summary>Kerf (decision 11906): as <see cref="Box(double, double, double)"/>, and whether the box is proved to hold the
    /// arc: always, the curve cut to the arc, whose poles' hull holds it.</summary>
    public Box2d Box(double u1, double u2, double tol, out bool proved)
    {
        proved = true;
        return Box(u1, u2, tol);
    }

    public Box2d Box(double u1, double u2, double tol)
    {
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
        for (int idx = 1; idx <= curve.PoleCount; ++idx)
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

    /// <summary>Compute precise bounding box using numerical optimization.</summary>
    public Box2d BoxOptimal(double u1, double u2, double tol)
    {
        CurveAdaptor2D gaCurve = new(_geom);
        return SplineHelpers.CurveBoxOptimal(gaCurve, u1, u2, tol);
    }
}
