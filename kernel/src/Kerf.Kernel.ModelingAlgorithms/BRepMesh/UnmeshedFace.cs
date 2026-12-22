// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: a face the mesher didn't mesh, a step of it said so or not (decision 2742).
/// </summary>
/// <param name="Index">The face's index in the shape's distinct faces (<see cref="MeshExtraction.Faces"/>).</param>
/// <param name="Face">The face.</param>
/// <param name="Empty">Whether it holds no triangle of any area: false only for a face a step of the mesher marked failed
/// that kept triangles with area, which a message then names without saying why.</param>
internal readonly record struct UnmeshedFace(int Index, Shape Face, bool Empty);
