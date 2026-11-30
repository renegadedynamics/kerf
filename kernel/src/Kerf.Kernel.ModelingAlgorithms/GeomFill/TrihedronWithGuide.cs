// Port of: src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_TrihedronWithGuide.hxx
// Port of: src/ModelingAlgorithms/TKGeomAlgo/GeomFill/GeomFill_TrihedronWithGuide.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>Defines a trihedron along a curve with a guide curve.</summary>
internal abstract class TrihedronWithGuide : TrihedronLaw
{
    protected CurveAdaptorBase? _guide;
    protected CurveAdaptorBase? _trimG;
    protected Point3D _curPointOnGuide;

    public abstract CurveAdaptorBase Guide();

    public abstract void Origine(double param1, double param2);

    /// <summary>The current point on the guide found by D0, D1 or D2.</summary>
    public Point3D CurrentPointOnGuide() => _curPointOnGuide;

    /// <summary>
    /// Kerf (decision 12201, round 3): the guide's parameter of <see cref="CurrentPointOnGuide"/> where the search for it
    /// may run past the guide's ends (by the plane normal to the path), NaN where it can't.
    /// </summary>
    public double CurrentParameterOnGuide() => _curParamOnGuide;

    protected double _curParamOnGuide = double.NaN;
}
