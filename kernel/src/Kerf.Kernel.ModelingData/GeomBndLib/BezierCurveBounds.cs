// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BezierCurve.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BezierCurve.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a 3D Bezier curve (Geom_BezierCurve): the poles' convex hull reduced by sampling with a
/// deflection estimate.
/// </summary>
internal sealed class BezierCurveBounds : CurveBounds.ICurveEvaluator
{
    private readonly BezierCurve3D _geom;

    public BezierCurveBounds(BezierCurve3D curve)
    {
        _geom = curve;
    }

    public BezierCurve3D Geometry() => _geom;

    Curve3D? CurveBounds.ICurveEvaluator.CurveGeometry() => _geom;

    /// <summary>Compute bounding box for full curve.</summary>
    public Box Box(double tol) => Box(_geom.FirstParameter, _geom.LastParameter, tol);

    /// <summary>Compute bounding box for arc [theU1, theU2].</summary>
    public Box Box(double u1, double u2, double tol)
    {
        if (u1 < 0 || u2 > 1)
        {
            // Kerf (decision 12501): a range past a Bézier's [0, 1] is the curve continued there: the part inside it
            // bounded as before, each end's continuation by its own poles. OCCT samples the range, then clips the box to
            // the curve's poles, which don't hold the continuation
            BezierCurve3D g = _geom;
            if (BSplineCurveBounds.PastTheKnots(u1, u2, tol, 0, 1, (a, b) => Box(a, b, 0), g.Degree, KnotContinuation.BezierKnots(g.Degree),
                                                   g.Degree + 1, i => (g.Pole(i + 1), g.IsRational ? g.Weight(i + 1) : 1)) is { } past)
            {
                return past;
            }
            // Every overhang on its knot (decision 12503): bounded as OCCT bounds the range, below
        }

        const double weakness = 1.5;
        CurveAdaptor gaCurve = new(_geom);
        Box sampledBox = new();
        double deflection = SplineHelpers.FillBox(ref sampledBox, gaCurve, u1, u2, _geom.Degree);
        sampledBox.Enlarge(weakness * deflection);
        Box box = new();
        SplineHelpers.ReduceSplineBox(_geom.InternalPoles(), sampledBox, ref box);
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
