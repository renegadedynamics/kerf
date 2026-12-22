// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib_EdgeError.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib_FaceError.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib_ShellError.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib_WireError.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib_ShapeModification.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Construction.Library;

/// <summary>Errors of <see cref="LibraryMakeEdge"/> and <see cref="LibraryMakeEdge2d"/>.</summary>
internal enum LibraryEdgeError
{
    EdgeDone,
    PointProjectionFailed,
    ParameterOutOfRange,
    DifferentPointsOnClosedCurve,
    PointWithInfiniteParameter,
    DifferentsPointAndParameter,
    LineThroughIdenticPoints,
    // Kerf: a piece of a periodic curve shorter than its parameters resolve, which OCCT took for the whole curve
    PieceTooShort,
}

/// <summary>Errors of <see cref="LibraryMakeFace"/>.</summary>
internal enum LibraryFaceError
{
    FaceDone,
    NoFace,
    NotPlanar,
    CurveProjectionFailed,
    ParametersOutOfRange,
    // Kerf: bounds on a periodic surface closer than its parameters resolve, which OCCT took for the whole period
    ParametersTooClose,
}

/// <summary>Errors of <see cref="LibraryMakeShell"/>.</summary>
internal enum LibraryShellError
{
    ShellDone,
    EmptyShell,
    DisconnectedShell,
    ShellParametersOutOfRange,
}

/// <summary>Errors of <see cref="LibraryMakeWire"/>.</summary>
internal enum LibraryWireError
{
    WireDone,
    EmptyWire,
    DisconnectedWire,
    NonManifoldWire,
}

/// <summary>Modification type after a topological operation.</summary>
internal enum LibraryShapeModification
{
    Preserved,
    Deleted,
    Trimmed,
    Merged,
    BoundaryModified,
}
