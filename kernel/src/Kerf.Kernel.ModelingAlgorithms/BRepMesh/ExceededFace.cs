// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: a face whose mesh is further from the surface than the deflection it was kept to, by a sphere's or a torus's guard
/// (decisions 1929, 1953, 2056, 2071) or by the bound on its triangles once made (decisions 10201, 10209).
/// </summary>
/// <param name="Index">The face's index in the shape's distinct faces (<see cref="MeshExtraction.Faces"/>).</param>
/// <param name="Face">The face.</param>
/// <param name="Limit">The deflection the face was kept to: the deflection asked, or at a relative deflection the face's own.</param>
/// <param name="Deviation">The most the mesh can be from the surface, in model units: the larger of the bound and the guard's figure.</param>
/// <param name="Measured">The furthest point of the mesh measured from the surface, in model units.</param>
internal readonly record struct ExceededFace(int Index, Shape Face, double Limit, double Deviation, double Measured);
