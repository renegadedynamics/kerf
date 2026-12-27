// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

#nullable disable warnings

using Kerf.Engine.Booleans.Legacy.Data;
using Kerf.Engine.Extrema;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Fillets;

/// <summary>
/// Where a rounded edge ends at a wall that one of its two faces runs tangent into, as a bar's top edge at a round boss as wide
/// as the bar (Kerf's; decision 88701).
/// </summary>
/// <remarks>
/// OCCT takes the contact on that face for one that has to be carried past the vertex, and adds an edge from the vertex to the contact's
/// end. But the contact ends on the smooth edge between the face and the wall, on the near side of the vertex, so the added edge ran
/// back over that one: a spur, and an invalid solid with the right surfaces.
/// </remarks>
internal abstract partial class FilletBuilderBase
{
    // The face at the end, where one contact ends on an edge of it and the other crosses, within it, the smooth edge between it and the
    // other face beside the rounded edge: that contact's end is set there, as OCCT sets one that leaves its face by an edge, and the vertex
    // goes. Null where the end isn't so
    private Face? EndsOnTangentEdge(Vertex vtx, Spine spine, SurfData data, bool isfirst)
    {
        DsDataStructure dStr = _ds.ChangeDS();
        if (spine.IsPeriodic || data.IndexOfS1() <= 0 || data.IndexOfS2() <= 0 || data.Vertex(isfirst, 1).IsOnArc == data.Vertex(isfirst, 2).IsOnArc)
        {
            return null;
        }
        int inAir = data.Vertex(isfirst, 1).IsOnArc ? 2 : 1;
        Edge ending = spine.Edges(isfirst ? 1 : spine.EdgeCount), left = data.Vertex(isfirst, 3 - inAir).Arc();
        Face over = ShapeCasts.Face(dStr.Shape(data.Index(inAir))), under = ShapeCasts.Face(dStr.Shape(data.Index(3 - inAir)));
        if (OtherEdge(over, vtx, ending) is not { } side || OtherEdge(under, vtx, ending) is not { } foot || !foot.IsSame(left)
            || OtherFace(side, over) is not { } end || OtherFace(foot, under) is not { } same || !end.IsSame(same) || !ChFi3d.IsTangentFaces(side, end, over))
        {
            return null;
        }

        ref FaceInterference contact = ref data.ChangeInterference(inAir);
        if (contact.LineIndex() == 0)
        {
            return null;
        }
        double from = contact.FirstParameter(), to = contact.LastParameter(), past = 0.5 * (to - from);
        Curve3D line = dStr.Curve(contact.LineIndex()).Curve();
        CurveAdaptor along = line.IsPeriodic ? new CurveAdaptor(line)
            : new CurveAdaptor(line, Math.Max(from - (isfirst ? past : 0), line.FirstParameter), Math.Min(to + (isfirst ? 0 : past), line.LastParameter));
        var edge = new EdgeCurveAdaptor(side);
        var crossing = new ExtCC(along, edge);
        if (!crossing.IsDone || crossing.IsParallel)
        {
            return null;
        }
        int nearest = 0;
        for (int i = 1; i <= crossing.ExtCount; i++)
        {
            if (nearest == 0 || crossing.SquareDistance(i) < crossing.SquareDistance(nearest))
            {
                nearest = i;
            }
        }
        double tolerance = Math.Max(_tolapp3d, Tool.Tolerance(side));
        if (nearest == 0 || crossing.SquareDistance(nearest) > tolerance * tolerance)
        {
            return null;
        }
        crossing.Points(nearest, out POnCurv onLine, out POnCurv onEdge);

        // Clear of both the edge's vertices
        double first = edge.FirstParameter(), last = edge.LastParameter(), at = onEdge.Parameter();
        Point3D point = onEdge.Value();
        if (at <= first || at >= last || point.DistanceTo(edge.Value(first)) <= tolerance || point.DistanceTo(edge.Value(last)) <= tolerance)
        {
            return null;
        }

        // The part of the edge between the vertex and the point goes
        ref CommonPoint reached = ref data.ChangeVertex(isfirst, inAir);
        reached.SetArc(tolerance, side, at, Tool.Parameter(vtx, side) < at ? Forward : Reversed);
        reached.SetPoint(point);
        contact.SetParameter(onLine.Parameter(), isfirst);
        return end;
    }
}
