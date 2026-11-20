// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Mode.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Offsets;

/// <summary>
/// The construction modes of the 3D offset. Kept for the port's signatures only: OCCT's
/// <c>BRepOffset_MakeOffset::Initialize</c> takes a mode and stores nothing of it, so the engine builds the skin whatever is
/// passed. It is internal, and the public options offer no mode, so a pipe or both sides can't be asked for and quietly
/// given the skin.
/// </summary>
internal enum OffsetMode
{
    /// <summary>The offset is a skin around the shape (a side of it): the only mode built.</summary>
    Skin,
    /// <summary>The offset of an open shape is a pipe around it. Not built: the engine makes the skin.</summary>
    Pipe,
    /// <summary>The offset is made on both sides of the shape. Not built: the engine makes the skin.</summary>
    RectoVerso,
}
