// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// Chamfers that run on, along edges tangent to those asked, to a vertex where the faces beside them meet smoothly (unit 16D):
/// a box's vertical edges, its top edges filleted first, run on up the mitre between two fillets to where it meets the top,
/// and there the other edges are the fillets' tangent seams. ChFi3d's corner there degenerates, Kerf's corner rule needs the
/// other edges convex or concave, and taken as convex the fuse can't split a band that grazes the faces, so the chamfer
/// fails whatever its length, but for lengths at which the contacts happen to end clear of the seams by more than the
/// tolerance (0.5 and 0.6 on a 30 by 20 by 10 box with fillets of 2, as in native OCCT). What's found here only words the
/// failure; it never decides whether a chamfer is built.
/// </summary>
internal static partial class ChamferMeet
{
    /// <summary>
    /// The vertices where <paramref name="chamfer"/>'s stripes, run on past the edges asked along edges tangent to them, end
    /// where every other edge is between two faces tangent to each other, in the stripes' order; and how many of the edges asked
    /// are on those stripes. None where there's no such vertex.
    /// </summary>
    internal static (Point3D[] Vertices, Edge[] Edges) SmoothEnds(Shape shape, MakeChamfer chamfer, ChamferSpec[] specs)
    {
        ChBuilder builder = chamfer.InternalBuilder();
        Face[] faces = shape.AllFaces().ToArray();
        Edge[] all = shape.AllEdges().ToArray();
        var vertices = new List<Vertex>();
        var asked = new List<Edge>();
        foreach (Stripe stripe in builder._listStripe)
        {
            if (stripe.Spine() is not { EdgeCount: > 0 } spine || spine.FirstVertex().IsSame(spine.LastVertex()))
            {
                continue;
            }
            Edge[] own = [.. Enumerable.Range(1, spine.EdgeCount).Select(spine.Edges)];
            bool any = false;
            foreach ((Vertex end, Edge last) in new[] { (spine.FirstVertex(), own[0]), (spine.LastVertex(), own[^1]) })
            {
                // Reached along an edge that was run on to, not one asked, and where ChFi3d's corner failed
                if (specs.Any(s => s.Edge.IsSame(last)) || !builder._badvertices.Any(v => v.IsSame(end)))
                {
                    continue;
                }
                Edge[] others = [.. all.Where(e => !Tool.Degenerated(e) && !own.Any(o => o.IsSame(e)) && e.AllVertices().Any(v => v.IsSame(end)))];
                if (others.Length == 0 || !others.All(e => Smooth(faces, e)))
                {
                    continue;
                }
                any = true;
                if (!vertices.Any(v => v.IsSame(end)))
                {
                    vertices.Add(end);
                }
            }
            if (any)
            {
                asked.AddRange(own.Where(e => specs.Any(s => s.Edge.IsSame(e)) && !asked.Any(a => a.IsSame(e))));
            }
        }
        return ([.. vertices.Select(static v => v.Point)], [.. asked]);
    }

    // Between two faces tangent to each other at its middle
    private static bool Smooth(Face[] faces, Edge edge) =>
        faces.Count(f => OnFace(edge, f)) == 2 && IsConvex(faces, edge) is null;
}
