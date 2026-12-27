// Port of: src/ModelingAlgorithms/TKMesh/IMeshData/IMeshData_TessellatedShape.hxx
// Port of: src/ModelingAlgorithms/TKMesh/IMeshData/IMeshData_TessellatedShape.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Engine.Meshing.Model;

/// <summary>A discrete shape with a deflection (<see cref="RealLast"/> until set).</summary>
internal abstract class TessellatedShapeModel : ShapeModel
{
    private double _deflection;

    /// <summary>An entity with a null shape.</summary>
    protected TessellatedShapeModel()
    {
        _deflection = RealLast();
    }

    /// <summary>An entity of the given shape.</summary>
    protected TessellatedShapeModel(in Shape shape) : base(shape)
    {
        _deflection = RealLast();
    }

    /// <summary>The deflection of the discrete model.</summary>
    public double GetDeflection() => _deflection;

    /// <summary>Sets the deflection of the discrete model.</summary>
    public void SetDeflection(double value) => _deflection = value;

    /// <summary>
    /// Kerf: the deflection the options ask of the entity, before its tolerances raise it (decision 84401); 0 until worked
    /// out. <see cref="GetDeflection"/> is raised to an edge's vertices' distance from its curve and to twice a face's
    /// largest tolerance, as OCCT has it, so a mesh kept to that isn't a mesh kept to what was asked.
    /// </summary>
    internal double AskedDeflection { get; set; }
}
