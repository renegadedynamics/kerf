// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Topology;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: a face whose mesh is, or may be, further from the surface than the deflection it was kept to, by the bound on its
/// triangles once made (decisions 2860, 2868, 2869), or where it wasn't measured by its guard's figure (decision 2071).
/// </summary>
/// <param name="Index">The face's index in the shape's distinct faces (<see cref="MeshExtraction.Faces"/>).</param>
/// <param name="Face">The face.</param>
/// <param name="Limit">The deflection the face was kept to: the deflection asked, or at a relative deflection the face's own.</param>
/// <param name="Deviation">The most the mesh can be from the surface, in model units: its bound.</param>
/// <param name="Measured">The furthest point of the mesh measured from the surface, in model units.</param>
/// <param name="Unfooted">The furthest point whose foot wasn't found, from the point of the surface it reached: at most its distance.</param>
/// <param name="Proven">Whether the bound is proven, not sampled (decision 2869).</param>
/// <param name="Kind">What <paramref name="Measured"/> is: the point's distance from the surface, at least it, or its distance from its foot.</param>
/// <param name="Edges">The furthest a point of the face's own edges is from its surface: the mesh shares it with the face beside (decision 84401).</param>
/// <param name="Raised">The deflection the mesh was made to where the edges' tolerances raise it over the limit; 0 where they don't.</param>
internal readonly record struct ExceededFace(int Index, Shape Face, double Limit, double Deviation, double Measured, double Unfooted = 0.0, bool Proven = true,
                                             FootKind Kind = FootKind.Exact, double Edges = 0.0, double Raised = 0.0);
