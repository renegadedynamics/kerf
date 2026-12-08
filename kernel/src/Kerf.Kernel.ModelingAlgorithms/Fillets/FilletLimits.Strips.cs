// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The width of a strip of a planar face that turns back into itself (unit 18E): an L's or a T's arm, between an edge and a parallel
/// edge of the same face facing it. Over the stretch where the two overlap, a contact line further in than that is off the face, as for
/// a four-sided face's width (decision 1898), so it's a limit; at it, only Kerf's constructions are trusted. One rule with unit 18C's
/// insets: a four-sided face has its width, a convex face of straight edges its inset (where the stepped-in contact lines close up,
/// for fillets and chamfers alike), and any other face of straight edges its strips.
/// </summary>
internal static partial class FilletLimits
{
    // From the edge, square to it into the face, to the first of the face's other edges over the edge's own length: a width only if
    // that first edge is a parallel one, overlapping the edge by more than the tolerance, and the face past it turns away by more than
    // ChFi3d calls tangent, as Width asks of a four-sided face's far side. Any other edge nearer, or as near across the overlap, and
    // there's no strip, so no width
    private static double? StripWidth(Neighbours neighbours, Face face, Edge edge, Direction3D normal, Direction3D inward, in Point3D start, in Point3D end,
                                      out Edge opposite, out double tolerance)
    {
        opposite = default;
        tolerance = Tolerance;
        IReadOnlyCollection<Edge> edges = neighbours.Edges(face);
        if (edges.Any(static e => Tool.Degenerated(e) || e.AllVertices().Length != 2 || new EdgeCurveAdaptor(e).GetType() != CurveKind.Line))
        {
            return null;
        }
        Vector3D along = new(start, end);
        double length = along.Magnitude;
        along *= 1 / length;
        Vector3D across = new(inward);
        double slack = Math.Max(Tolerance, Tool.Tolerance(face));
        double nearest = double.MaxValue;
        Edge parallel = default;
        foreach (Edge other in edges)
        {
            if (other.IsSame(edge))
            {
                continue;
            }
            Vertex[] ends = [.. other.AllVertices()];
            Point3D a = Tool.Pnt(ends[0]), b = Tool.Pnt(ends[1]);
            double ua = new Vector3D(start, a).Dot(along), ub = new Vector3D(start, b).Dot(along);
            double wa = new Vector3D(start, a).Dot(across), wb = new Vector3D(start, b).Dot(across);

            // Clipped to the edge's own stretch, open at its ends, where the edges beside it start
            double lo = Math.Max(Math.Min(ua, ub), slack), hi = Math.Min(Math.Max(ua, ub), length - slack);
            if (hi < lo)
            {
                continue;
            }
            double w1, w2;
            if (Math.Abs(ub - ua) <= 1e-12)
            {
                w1 = wa;
                w2 = wb;
            }
            else
            {
                w1 = wa + (wb - wa) * (lo - ua) / (ub - ua);
                w2 = wa + (wb - wa) * (hi - ua) / (ub - ua);
            }
            double least = Math.Min(w1, w2);
            if (least <= slack)
            {
                return null; // an edge that comes back to the edge itself, or crosses behind it: no strip
            }
            bool isParallel = Math.Abs(wa - wb) <= slack && hi - lo > slack;
            if (least < nearest - slack || (isParallel && least <= nearest + slack && parallel.IsDefault))
            {
                parallel = isParallel ? other : default;
                nearest = isParallel ? Math.Min(nearest, least) : least;
            }
        }
        if (parallel.IsDefault || !TurnsBack(neighbours, face, normal))
        {
            return null; // a convex face's limit is its inset's
        }
        tolerance = WidthTolerance(face, edge, parallel);
        Face[] beyond = [.. neighbours.Faces(parallel).Where(f => !f.IsSame(face))];
        if (beyond.Length != 1 || neighbours.Normal(beyond[0]) is not { } next || next.Dot(normal) >= 1 - 1e-9)
        {
            return null;
        }
        bool wellApart = next.Dot(normal) < WellApart && Tool.Continuity(parallel, face, beyond[0]) == Continuity.C0;
        if (!wellApart && Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(parallel, face, beyond[0]))
        {
            return null;
        }
        opposite = parallel;
        return nearest;
    }

    // Whether the face turns back into itself at a corner: an edge running from it away from the face's side of the other edge there,
    // as at an L's inner corner, or at any corner of a hole in it
    private static bool TurnsBack(Neighbours neighbours, Face face, Direction3D normal)
    {
        foreach (Edge edge in neighbours.Edges(face))
        {
            var curve = new EdgeCurveAdaptor(edge);
            Vector3D tangent = new(curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter()));
            if (edge.Orientation == Orientation.Reversed)
            {
                tangent *= -1;
            }
            Vector3D inward = new Vector3D(normal).Cross(tangent);
            foreach (Vertex end in edge.AllVertices())
            {
                foreach (Edge other in neighbours.Edges(face))
                {
                    Vertex[] theirs = [.. other.AllVertices()];
                    if (other.IsSame(edge) || theirs.Length != 2)
                    {
                        continue;
                    }
                    int at = Array.FindIndex(theirs, v => v.IsSame(end));
                    if (at < 0)
                    {
                        continue;
                    }
                    Vector3D away = new(Tool.Pnt(theirs[at]), Tool.Pnt(theirs[1 - at]));
                    if (away.Dot(inward) < -1e-9 * away.Magnitude * inward.Magnitude)
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }
}
