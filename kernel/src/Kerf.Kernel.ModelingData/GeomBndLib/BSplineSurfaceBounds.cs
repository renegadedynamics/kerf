// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineSurface.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineSurface.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;

using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a B-spline surface (Geom_BSplineSurface): the convex hull of the poles that influence
/// the patch (selected through the knots), grid sampling outside the surface's bounds, sampling + PSO/Powell
/// optimization for <c>BoxOptimal</c>.
/// </summary>
internal sealed class BSplineSurfaceBounds : SurfaceBounds.ISurfaceEvaluator
{
    private readonly BSplineSurface _geom;

    public BSplineSurfaceBounds(BSplineSurface surf)
    {
        _geom = surf;
    }

    public BSplineSurface Geometry() => _geom;

    /// <summary>Compute bounding box for full surface.</summary>
    public Box Box(double tol)
    {
        _geom.ParameterBounds(out double uMin, out double uMax, out double vMin, out double vMax);
        return Box(uMin, uMax, vMin, vMax, tol);
    }

    /// <summary>Compute bounding box for surface patch [theUMin, theUMax] x [theVMin, theVMax].</summary>
    public Box Box(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        Box box = new();
        double pTol = global::Kerf.Engine.Foundation.Precision.Parametric(global::Kerf.Engine.Foundation.Precision.Confusion());

        // The hull of the poles acting over the patch. Kerf (K-40, decision 12401): a periodic direction's range is taken
        // wherever it lies, across the seam or past the stored period, by whole periods (PoleWindow); OCCT samples a grid for
        // any range past the stored bounds, and the surface bulges past the samples. Only a non-periodic direction extended
        // past its knots is sampled, as OCCT does, its poles no longer holding it.
        PoleWindow? uPoles = PoleWindow.Of(_geom.InternalUKnots(), _geom.InternalUMultiplicities(), _geom.UDegree, _geom.UPoleCount,
                                           _geom.IsUPeriodic, uMin, uMax, pTol);
        PoleWindow? vPoles = PoleWindow.Of(_geom.InternalVKnots(), _geom.InternalVMultiplicities(), _geom.VDegree, _geom.VPoleCount,
                                           _geom.IsVPeriodic, vMin, vMax, pTol);
        if (uPoles is { } us && vPoles is { } vs)
        {
            NCollection_Array2<Point3D> poles = _geom.InternalPoles();
            for (int i = us.First; i <= us.Last; i++)
            {
                int ip = us.Pole(i);
                for (int j = vs.First; j <= vs.Last; j++)
                {
                    box.Add(poles[ip, vs.Pole(j)]);
                }
            }
            box.Enlarge(tol);
            return box;
        }

        // Out of geometry bounds: fall back to grid sampling.
        // OCCT samples the grid without enlarging the box by a deflection estimate (occt-issues.md).
        SurfaceAdaptor gaSurf = new(_geom);
        int nbUSamples = SamplingHelpers.ComputeNbUSamples(gaSurf);
        int nbVSamples = SamplingHelpers.ComputeNbVSamples(gaSurf);

        NCollection_Array1<double> uParams = new(1, nbUSamples);
        NCollection_Array1<double> vParams = new(1, nbVSamples);
        for (int i = 1; i <= nbUSamples; i++)
        {
            uParams.SetValue(i, uMin + ((uMax - uMin) * (i - 1) / (nbUSamples - 1)));
        }
        for (int j = 1; j <= nbVSamples; j++)
        {
            vParams.SetValue(j, vMin + ((vMax - vMin) * (j - 1) / (nbVSamples - 1)));
        }

        SurfaceGrid evaluator = new(gaSurf);
        NCollection_Array2<Point3D> grid = evaluator.EvaluateGrid(uParams, vParams);
        for (int i = grid.LowerRow(); i <= grid.UpperRow(); i++)
        {
            for (int j = grid.LowerCol(); j <= grid.UpperCol(); j++)
            {
                box.Add(grid.Value(i, j));
            }
        }
        box.Enlarge(tol);
        return box;
    }

    /// <summary>Compute precise bounding box for full surface.</summary>
    public Box BoxOptimal(double tol)
    {
        _geom.ParameterBounds(out double uMin, out double uMax, out double vMin, out double vMax);
        return BoxOptimal(uMin, uMax, vMin, vMax, tol);
    }

    /// <summary>Compute precise bounding box using numerical optimization.</summary>
    /// <remarks>OCCT's body is GeomBndLib_BezierSurface::BoxOptimal's text after the adaptor; it is shared.</remarks>
    public Box BoxOptimal(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        SurfaceAdaptor gaSurf = new(_geom);
        return BezierSurfaceBounds.SurfaceBoxOptimal(gaSurf, uMin, uMax, vMin, vMax, tol);
    }
}
