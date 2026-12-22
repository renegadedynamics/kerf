// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_OffsetSurface.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_OffsetSurface.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using static Kerf.Geometry.SurfaceKind;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for an offset surface (Geom_OffsetSurface): through its analytic equivalent surface when
/// it has one, otherwise the basis surface's box enlarged by |offset|.
/// </summary>
internal sealed class OffsetSurfaceBounds : SurfaceBounds.ISurfaceEvaluator
{
    private readonly global::Kerf.Geometry.OffsetSurface _geom;

    public OffsetSurfaceBounds(global::Kerf.Geometry.OffsetSurface surf)
    {
        _geom = surf;
    }

    public global::Kerf.Geometry.OffsetSurface Geometry() => _geom;

    /// <summary>Compute bounding box for full surface.</summary>
    public Box Box(double tol)
    {
        _geom.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return Box(u1, u2, v1, v2, tol);
    }

    /// <summary>Compute bounding box for surface patch [theUMin, theUMax] x [theVMin, theVMax].</summary>
    public Box Box(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        Surface? equiv = Equivalent(vMin, vMax);
        if (equiv is not null)
        {
            SurfaceBounds surfEval0 = new(equiv);
            if (surfEval0.GetType() != OtherSurface)
            {
                return surfEval0.Box(uMin, uMax, vMin, vMax, tol);
            }
        }

        // Conservative fallback: basis surface box enlarged by |offset|.
        Surface basis = _geom.BasisSurface;
        double offset = Math.Abs(_geom.Offset);
        SurfaceBounds surfEval = new(basis);
        Box localBox = surfEval.Box(uMin, uMax, vMin, vMax, 0.0);
        // OCCT: Enlarge keeps the larger gap, so the tolerance is not added to the offset (occt-issues.md).
        localBox.Enlarge(offset);
        localBox.Enlarge(tol);
        return localBox;
    }

    /// <summary>Compute precise bounding box for full surface.</summary>
    public Box BoxOptimal(double tol)
    {
        _geom.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return BoxOptimal(u1, u2, v1, v2, tol);
    }

    /// <summary>Compute precise bounding box for surface patch using PSO numerical optimization.</summary>
    public Box BoxOptimal(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        // Try the analytic equivalent surface first (e.g. offset plane -> plane).
        Surface? equiv = Equivalent(vMin, vMax);
        if (equiv is not null)
        {
            SurfaceBounds surfEval = new(equiv);
            if (surfEval.GetType() != OtherSurface)
            {
                return surfEval.BoxOptimal(uMin, uMax, vMin, vMax, tol);
            }
        }
        else if (_geom.EquivalentSurface() is ConicalSurface)
        {
            // Kerf: an offset cone past its reference nappe, which the adaptor's search would read as the equivalent cone
            // alone (below): the bound that holds both sheets
            return Box(uMin, uMax, vMin, vMax, tol);
        }

        // Sample the actual offset surface directly for a tight bounding box.
        SurfaceAdaptor adaptor = new(_geom);
        OtherSurfaceBounds other = new(adaptor);
        return other.BoxOptimal(uMin, uMax, vMin, vMax, tol);
    }

    // Kerf (decision 2977): the equivalent surface, where it is the offset over the range. An offset cone's (OCCT's
    // Surface()) is the cone its reference nappe moves to, R + d·cos α about an apex moved along the axis; past the apex,
    // on the other nappe, the offset's own normal turns over and the offset moves the other way, so there the equivalent
    // is the wrong sheet, 2d from the offset as its general formula evaluates it. Which one a face is depends on its
    // history (as made, the surface evaluates through the equivalent; reversed or transformed, through the formula, as
    // OCCT drops the representation then), so a range that reaches past the apex has no equivalent here, and is bounded
    // by the basis grown by the offset, which holds both
    private Surface? Equivalent(double vMin, double vMax)
    {
        Surface? equiv = _geom.EquivalentSurface();
        if (equiv is not ConicalSurface)
        {
            return equiv;
        }
        Surface basis = _geom.BasisSurface;
        while (basis is TrimmedSurface trimmed)
        {
            basis = trimmed.BasisSurface;
        }
        if (basis is not ConicalSurface cone)
        {
            return null;
        }
        double sin = Math.Sin(cone.SemiAngle.Radians);
        return cone.ReferenceRadius + vMin * sin >= 0 && cone.ReferenceRadius + vMax * sin >= 0 ? equiv : null;
    }
}
