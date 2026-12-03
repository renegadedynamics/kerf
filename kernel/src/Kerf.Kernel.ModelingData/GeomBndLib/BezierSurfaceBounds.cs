// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BezierSurface.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BezierSurface.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;

using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a Bezier surface (Geom_BezierSurface): the poles' convex hull for the full surface, grid
/// sampling for trimmed patches, sampling + PSO/Powell optimization for <c>BoxOptimal</c>.
/// </summary>
internal sealed class BezierSurfaceBounds : SurfaceBounds.ISurfaceEvaluator
{
    private readonly BezierSurface _geom;

    public BezierSurfaceBounds(BezierSurface surf)
    {
        _geom = surf;
    }

    public BezierSurface Geometry() => _geom;

    /// <summary>Compute bounding box for full surface.</summary>
    public Box Box(double tol)
    {
        Box box = new();

        // For full Bezier surface, use convex hull of all poles.
        NCollection_Array2<Point3D> poles = _geom.InternalPoles();
        for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
        {
            for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
            {
                box.Add(poles.Value(i, j));
            }
        }
        box.Enlarge(tol);
        return box;
    }

    /// <summary>Compute bounding box for surface patch [theUMin, theUMax] x [theVMin, theVMax].</summary>
    public Box Box(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        Box box = new();
        double pTol = global::Kerf.Engine.Foundation.Precision.Parametric(global::Kerf.Engine.Foundation.Precision.Confusion());
        _geom.ParameterBounds(out double u1, out double u2, out double v1, out double v2);

        // Kerf (decision 12503): an overhang past [0, 1] proved to be rounding that the box's growth holds is taken as on
        // the edge of [0, 1], as OCCT takes it; any other is the surface continued, below
        if (uMin < u1 || uMax > u2 || vMin < v1 || vMax > v2)
        {
            double cu0 = Math.Max(uMin, u1), cu1 = Math.Min(uMax, u2), cv0 = Math.Max(vMin, v1), cv1 = Math.Min(vMax, v2);
            if (cu1 >= cu0 && cv1 >= cv0 && SubPatchPoles(cu0, cu1, cv0, cv1) is { } inner)
            {
                Box inside = new();
                inner.ForEach(p => inside.Add(p));
                bool OnTheKnot(double knot, double far, double overhang, double a, double b, double c, double d) =>
                    !(overhang > 0) || (SubPatchPoles(a, b, c, d) is { } sliver && KnotContinuation.OnTheKnot(knot, far, overhang, inside, sliver, tol));
                if (OnTheKnot(u1, uMax, u1 - uMin, uMin, u1, vMin, vMax) && OnTheKnot(u2, uMin, uMax - u2, u2, uMax, vMin, vMax)
                    && OnTheKnot(v1, vMax, v1 - vMin, uMin, uMax, vMin, v1) && OnTheKnot(v2, vMin, vMax - v2, uMin, uMax, v2, vMax))
                {
                    (uMin, uMax, vMin, vMax) = (cu0, cu1, cv0, cv1);
                }
            }
        }

        // Check if the parameters match the full surface bounds. Kerf (decision 12501): only from inside them, as a range
        // past them reaches the surface's continuation, which the poles don't hold
        if (uMin >= u1 && vMin >= v1 && uMax <= u2 && vMax <= v2
            && uMin - u1 <= pTol && vMin - v1 <= pTol && u2 - uMax <= pTol && v2 - vMax <= pTol)
        {
            // Full surface: use convex hull of all poles.
            return Box(tol);
        }

        // Kerf (K-40, decision 12402): a patch is bounded by the hull of its own poles, cut out of the surface's by de
        // Casteljau's construction on the weighted poles. OCCT samples a grid of points there, which the surface bulges past
        // between samples. Kerf (decision 12501): a patch reaching past [0, 1] × [0, 1] is cut out the same way, whatever
        // the overhang, the construction's affine combinations continuing the surface's polynomial, as evaluating it there
        // does; where a continued weight isn't positive the hull proves nothing, and the box is the whole space, never short
        if (SubPatchHull(uMin, uMax, vMin, vMax, tol) is { } hull)
        {
            return hull;
        }
        box.Open(BoxSides.Whole, BoxOpening.Fallback("a continuation past its knots through a zero of its weight, which no finite box holds"));
        return box;
    }

    // The hull of the poles of the patch [uMin, uMax] × [vMin, vMax] of the surface: its rows cut to the range in U, then its
    // columns in V, each by de Casteljau's construction on the weighted poles (within [0, 1] × [0, 1] convex combinations, so
    // the weights stay positive and the hull holds the patch); null where a weight comes out not positive
    private Box? SubPatchHull(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        if (SubPatchPoles(uMin, uMax, vMin, vMax) is not { } points)
        {
            return null;
        }
        Box box = new();
        points.ForEach(p => box.Add(p));
        box.Enlarge(tol);
        return box;
    }

    // The poles of the patch [uMin, uMax] × [vMin, vMax], as SubPatchHull takes them; null where a weight isn't positive
    private List<Point3D>? SubPatchPoles(double uMin, double uMax, double vMin, double vMax)
    {
        NCollection_Array2<Point3D> poles = _geom.InternalPoles();
        NCollection_Array2<double>? weights = _geom.IsURational || _geom.IsVRational ? _geom.InternalWeightsArray() : null;
        int nu = poles.ColLength(), nv = poles.RowLength();
        int r0 = poles.LowerRow(), c0 = poles.LowerCol();
        var net = new double[nu, nv, 4];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                double w = weights is null ? 1.0 : weights.Value(r0 + i, c0 + j);
                Point3D p = poles.Value(r0 + i, c0 + j);
                (net[i, j, 0], net[i, j, 1], net[i, j, 2], net[i, j, 3]) = (w * p.X, w * p.Y, w * p.Z, w);
            }
        }
        var line = new double[Math.Max(nu, nv), 4];
        for (int j = 0; j < nv; j++)
        {
            Cut(line, nu, uMin, uMax, (k, c) => net[k, j, c], (k, c, x) => net[k, j, c] = x);
        }
        for (int i = 0; i < nu; i++)
        {
            Cut(line, nv, vMin, vMax, (k, c) => net[i, k, c], (k, c, x) => net[i, k, c] = x);
        }
        var points = new List<Point3D>(nu * nv);
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                double w = net[i, j, 3];
                if (!(w > 0))
                {
                    return null;
                }
                points.Add(new Point3D(net[i, j, 0] / w, net[i, j, 1] / w, net[i, j, 2] / w));
            }
        }
        return points;
    }

    // Replaces a Bézier polygon of n weighted points over [0, 1] with that of its piece over [a, b]: for 0 ≤ a, the first
    // part of a split at b, then the last part of that split at a / b; for a < 0, mirrored (the last part of a split at a,
    // then the first part of that at (b − a) / (1 − a)), as a / b would blow the rounding up where b is small beside a. The
    // construction's affine combinations extend the polynomial past [0, 1] where a or b lies outside it
    private static void Cut(double[,] line, int n, double a, double b, Func<int, int, double> get, Action<int, int, double> set)
    {
        for (int k = 0; k < n; k++)
        {
            for (int c = 0; c < 4; c++)
            {
                line[k, c] = get(k, c);
            }
        }
        if (a < 0)
        {
            CutBelow(line, n, a, b);
        }
        else if (b != 1)
        {
            // The first part of the split at b: the first point of each level of the construction
            for (int level = 1; level < n; level++)
            {
                for (int k = n - 1; k >= level; k--)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        line[k, c] = (1 - b) * line[k - 1, c] + b * line[k, c];
                    }
                }
            }
        }
        double t = a > 0 ? a / b : 0;
        if (t != 0)
        {
            // The last part of the split at t: the last point of each level
            for (int level = 1; level < n; level++)
            {
                for (int k = 0; k < n - level; k++)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        line[k, c] = (1 - t) * line[k, c] + t * line[k + 1, c];
                    }
                }
            }
        }
        for (int k = 0; k < n; k++)
        {
            for (int c = 0; c < 4; c++)
            {
                set(k, c, line[k, c]);
            }
        }
    }

    // The piece over [a, b] for a < 0: the last part of the split at a, then the first part of that at (b − a) / (1 − a)
    private static void CutBelow(double[,] line, int n, double a, double b)
    {
        for (int level = 1; level < n; level++)
        {
            for (int k = 0; k < n - level; k++)
            {
                for (int c = 0; c < 4; c++)
                {
                    line[k, c] = (1 - a) * line[k, c] + a * line[k + 1, c];
                }
            }
        }
        double s = (b - a) / (1 - a);
        for (int level = 1; level < n; level++)
        {
            for (int k = n - 1; k >= level; k--)
            {
                for (int c = 0; c < 4; c++)
                {
                    line[k, c] = (1 - s) * line[k - 1, c] + s * line[k, c];
                }
            }
        }
    }

    /// <summary>Compute precise bounding box for full surface.</summary>
    public Box BoxOptimal(double tol)
    {
        _geom.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return BoxOptimal(u1, u2, v1, v2, tol);
    }

    /// <summary>Compute precise bounding box using numerical optimization.</summary>
    public Box BoxOptimal(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        SurfaceAdaptor gaSurf = new(_geom);
        return SurfaceBoxOptimal(gaSurf, uMin, uMax, vMin, vMax, tol);
    }

    /// <summary>
    /// The body of OCCT's GeomBndLib_BezierSurface::BoxOptimal after its adaptor is built; GeomBndLib_BSplineSurface's
    /// is the same text, and calls it.
    /// </summary>
    internal static Box SurfaceBoxOptimal(SurfaceAdaptor aGASurf,
                                              double uMin,
                                              double uMax,
                                              double vMin,
                                              double vMax,
                                              double tol)
    {
        Box box = new();
        int nbUSamples = SamplingHelpers.ComputeNbUSamples(aGASurf, uMin, uMax);
        int nbVSamples = SamplingHelpers.ComputeNbVSamples(aGASurf, vMin, vMax);

        Span<double> coordMin = [RealLast(), RealLast(), RealLast()];
        Span<double> coordMax = [-RealLast(), -RealLast(), -RealLast()];
        Span<double> deflMax = [-RealLast(), -RealLast(), -RealLast()];

        double du = (uMax - uMin) / (nbUSamples - 1);
        double du2 = du / 2.0;
        double dv = (vMax - vMin) / (nbVSamples - 1);
        double dv2 = dv / 2.0;

        // Use batch grid evaluation with finer grid to include midpoints.
        int nbUSamplesFine = 2 * nbUSamples - 1;
        int nbVSamplesFine = 2 * nbVSamples - 1;
        NCollection_Array1<double> uParams = new(1, nbUSamplesFine);
        NCollection_Array1<double> vParams = new(1, nbVSamplesFine);
        for (int i = 1; i <= nbUSamplesFine; i++)
        {
            uParams.SetValue(i, uMin + (i - 1) * du2);
        }
        for (int j = 1; j <= nbVSamplesFine; j++)
        {
            vParams.SetValue(j, vMin + (j - 1) * dv2);
        }

        SurfaceGrid evaluator = new(aGASurf);
        NCollection_Array2<Point3D> fineGrid = OtherSurfaceBounds.Evaluated(evaluator.EvaluateGrid(uParams, vParams));

        NCollection_Array2<Xyz> pnts = new(1, nbUSamples, 1, nbVSamples);
        for (int i = 1; i <= nbUSamples; i++)
        {
            int iFine = 2 * i - 1;
            for (int j = 1; j <= nbVSamples; j++)
            {
                int jFine = 2 * j - 1;
                Point3D p = fineGrid.Value(iFine, jFine);
                pnts[i, j] = p.XYZ();
                for (int k = 0; k < 3; ++k)
                {
                    if (coordMin[k] > p.Coord(k + 1))
                    {
                        coordMin[k] = p.Coord(k + 1);
                    }
                    if (coordMax[k] < p.Coord(k + 1))
                    {
                        coordMax[k] = p.Coord(k + 1);
                    }
                }
                // U-midpoint deflection.
                if (i > 1)
                {
                    Xyz aPm = 0.5 * (pnts[i - 1, j] + pnts[i, j]);
                    Point3D aPM = fineGrid.Value(iFine - 1, jFine);
                    Xyz d = (aPM.XYZ() - aPm);
                    for (int k = 0; k < 3; ++k)
                    {
                        if (coordMin[k] > aPM.Coord(k + 1))
                        {
                            coordMin[k] = aPM.Coord(k + 1);
                        }
                        if (coordMax[k] < aPM.Coord(k + 1))
                        {
                            coordMax[k] = aPM.Coord(k + 1);
                        }
                        double diff = Math.Abs(d.Coord(k + 1));
                        if (deflMax[k] < diff)
                        {
                            deflMax[k] = diff;
                        }
                    }
                }
                // V-midpoint deflection.
                if (j > 1)
                {
                    Xyz aPm = 0.5 * (pnts[i, j - 1] + pnts[i, j]);
                    Point3D pm = fineGrid.Value(iFine, jFine - 1);
                    Xyz d = (pm.XYZ() - aPm);
                    for (int k = 0; k < 3; ++k)
                    {
                        if (coordMin[k] > pm.Coord(k + 1))
                        {
                            coordMin[k] = pm.Coord(k + 1);
                        }
                        if (coordMax[k] < pm.Coord(k + 1))
                        {
                            coordMax[k] = pm.Coord(k + 1);
                        }
                        double diff = Math.Abs(d.Coord(k + 1));
                        if (deflMax[k] < diff)
                        {
                            deflMax[k] = diff;
                        }
                    }
                }
            }
        }

        SamplingHelpers.AddCellCentres(fineGrid, pnts, nbUSamples, nbVSamples, coordMin, coordMax, deflMax);

        // Adjust minmax using PSO + Powell optimization.
        global::Kerf.Engine.Numerics.Optimisation.MathOpt.PSOSwarm keptSwarm = new();
        double eps = Max(tol, global::Kerf.Engine.Foundation.Precision.Confusion());
        for (int k = 0; k < 3; ++k)
        {
            double diff = deflMax[k];
            if (diff <= eps)
            {
                continue;
            }
            double cMin = coordMin[k];
            double cMax = coordMax[k];
            for (int i = 1; i <= nbUSamples; ++i)
            {
                for (int j = 1; j <= nbVSamples; ++j)
                {
                    SamplingHelpers.NeighbourhoodRange(fineGrid, nbUSamples, nbVSamples, i, j, k + 1, out double reachMin, out double reachMax);
                    if (reachMin - cMin < diff)
                    {
                        double anUMin = uMin + Max(0, i - 2) * du;
                        double anUMax = uMin + Min(nbUSamples - 1, i) * du;
                        double aVMin = vMin + Max(0, j - 2) * dv;
                        double aVMax = vMin + Min(nbVSamples - 1, j) * dv;
                        double locMin = OptimizationHelpers.AdjustExtrSurf(aGASurf, anUMin, anUMax, aVMin, aVMax, cMin, k + 1, eps, true, keptSwarm);
                        if (locMin < cMin)
                        {
                            cMin = locMin;
                        }
                    }
                    else if (cMax - reachMax < diff)
                    {
                        double anUMin = uMin + Max(0, i - 2) * du;
                        double anUMax = uMin + Min(nbUSamples - 1, i) * du;
                        double aVMin = vMin + Max(0, j - 2) * dv;
                        double aVMax = vMin + Min(nbVSamples - 1, j) * dv;
                        double locMax = OptimizationHelpers.AdjustExtrSurf(aGASurf, anUMin, anUMax, aVMin, aVMax, cMax, k + 1, eps, false, keptSwarm);
                        if (locMax > cMax)
                        {
                            cMax = locMax;
                        }
                    }
                }
            }
            coordMin[k] = cMin;
            coordMax[k] = cMax;
        }

        box.Add(new Point3D(coordMin[0], coordMin[1], coordMin[2]));
        box.Add(new Point3D(coordMax[0], coordMax[1], coordMax[2]));
        box.Enlarge(eps);
        return box;
    }
}
