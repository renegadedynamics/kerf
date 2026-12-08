// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BezierCurve2d.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BezierCurve2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a 2D Bezier curve (Geom2d_BezierCurve): the poles of the curve, segmented to the range
/// when it is a strict sub-range.
/// </summary>
internal sealed class BezierCurve2dBounds : Curve2dBounds.ICurve2dEvaluator
{
    private readonly BezierCurve2D _geom;

    public BezierCurve2dBounds(BezierCurve2D curve)
    {
        _geom = curve;
    }

    public BezierCurve2D Geometry() => _geom;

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
        if (u1 < 0 || u2 > 1)
        {
            // Kerf (decision 2683): a range past a Bézier's [0, 1] is the curve continued there: the part inside it
            // bounded as before, each end's continuation by its own poles, so the box is still proved. OCCT clamps the
            // range to [0, 1], dropping the part past it
            BezierCurve2D g = _geom;
            if (BSplineCurve2dBounds.PastTheKnots(u1, u2, tol, 0, 1, (a, b) => Box(a, b, 0), g.Degree, KnotContinuation.BezierKnots(g.Degree),
                                                     g.Degree + 1, i => (g.Pole(i + 1), g.IsRational ? g.Weight(i + 1) : 1)) is { } past)
            {
                return past;
            }
            // Every overhang on its knot (decision 2685): bounded as OCCT bounds the range, below
        }

        BezierCurve2D curve = _geom;
        double aU1 = curve.FirstParameter;
        double aU2 = curve.LastParameter;
        double trim1 = Max(u1, aU1);
        double trim2 = Min(u2, aU2);
        double eps = global::Kerf.Engine.Foundation.Precision.PConfusion();
        if (Math.Abs(aU1 - trim1) > eps || Math.Abs(aU2 - trim2) > eps)
        {
            Geometry2D copy = curve.Copy();
            curve = (BezierCurve2D)copy;
            curve.Segment(trim1, trim2);
        }

        Box2d box = new();
        for (int idx = 1; idx <= curve.ControlPointCount; ++idx)
        {
            box.Add(curve.Pole(idx));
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
