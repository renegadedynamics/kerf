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
using static Kerf.Engine.Extrema.ExtFlag;
using static Kerf.Engine.Fillets.Builder_0;
using static Kerf.Engine.Fillets.Builder_C1;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Fillets;

/// <summary>
/// Where a chamfered edge ends at a wall standing on one of its two faces, the wall's surface ends the chamfer (Kerf's; the
/// owner's ruling that a chamfer stops at its picked edge's end; decision 87801).
/// </summary>
/// <remarks>
/// The wall is the face across the edge on which one of the two faces beside the chamfered edge ends at its vertex, where that
/// edge turns the other way from the chamfered one (concave for a convex one, convex for a concave one). With three faces at
/// the vertex, the wall is the end face and OCCT extends it. With more, the other face beside the edge ends on another face,
/// and OCCT carries the chamfer on past the vertex until it leaves that one, cutting into what the wall belongs to.
/// </remarks>
internal abstract partial class FilletBuilderBase
{
    /// <summary>True for a chamfer that stops at a wall at its edge's end; false, as OCCT, for one that runs on past it.</summary>
    internal bool _stopsAtWalls;

    // Side: the face (1 or 2) the wall stands on. Next: the wall's other edge at the vertex
    private readonly record struct WallEnd(int Side, Face Wall, Edge Next);

    private WallEnd? WallAtEnd(Vertex vtx, Stripe stripe)
    {
        DsDataStructure dStr = _ds.ChangeDS();
        Spine spine = stripe.Spine();
        if (spine.IsPeriodic)
        {
            return null;
        }
        int num = ChFi3d_IndexOfSurfData(vtx, stripe, out int sens);
        bool isfirst = sens == 1;
        SurfData fd = stripe.SetOfSurfData().Value(num);
        Edge ending = spine.Edges(isfirst ? 1 : spine.EdgeCount);
        if (fd.IndexOfS1() <= 0 || fd.IndexOfS2() <= 0)
        {
            return null;
        }
        Face[] beside = [ShapeCasts.Face(dStr.Shape(fd.IndexOfS1())), ShapeCasts.Face(dStr.Shape(fd.IndexOfS2()))];
        if (beside[0].IsSame(beside[1]) || !Beside(ending, beside[0]) || !Beside(ending, beside[1]))
        {
            return null; // the chamfer has already run on to another face
        }

        TypeOfConcavity own = ChFi3d.DefineConnectType(ending, beside[0], beside[1], 1.0e-5, true);
        if (own is not (TypeOfConcavity.Convex or TypeOfConcavity.Concave))
        {
            return null;
        }
        TypeOfConcavity turned = own == TypeOfConcavity.Convex ? TypeOfConcavity.Concave : TypeOfConcavity.Convex;
        var across = new Face[2];
        var walls = new bool[2];
        for (int i = 0; i < 2; i++)
        {
            if (OtherEdge(beside[i], vtx, ending) is not { } side || OtherFace(side, beside[i]) is not { } face)
            {
                return null;
            }
            across[i] = face;
            walls[i] = ChFi3d.DefineConnectType(side, beside[i], face, 1.0e-5, true) == turned;
            CommonPoint contact = fd.Vertex(isfirst, i + 1);
            if (walls[i] && !(contact.IsOnArc && contact.Arc().IsSame(side)))
            {
                return null;
            }
        }

        // One face at the end is OCCT's own case
        if (across[0].IsSame(across[1]) || !(walls[0] || walls[1]))
        {
            return null;
        }

        // Where a wall's surface meets both contacts where they end, OCCT's end is that wall's already
        var stops = new bool[2];
        var atEnd = new bool[2];
        for (int i = 0; i < 2; i++)
        {
            stops[i] = walls[i] && Stops(i, out atEnd[i]);
        }
        if (!(stops[0] || stops[1]) || atEnd[0] || atEnd[1])
        {
            return null;
        }
        int on = stops[0] ? 0 : 1;
        if (stops[0] && stops[1])
        {
            // Between two walls the chamfer stops at the first it meets, going out along its edge
            var course = new EdgeCurveAdaptor(ending);
            course.D1(Tool.Parameter(vtx, ending), out Point3D _, out Vector3D way);
            if (Exploration.FirstVertex(ending).IsSame(vtx))
            {
                way = way.Reversed();
            }
            double further = way.Dot(new Vector3D(fd.Vertex(isfirst, 1).Point(), fd.Vertex(isfirst, 2).Point()));
            on = further >= 0 ? 0 : 1;
        }
        return OtherEdge(across[on], vtx, OtherEdge(beside[on], vtx, ending)!.Value) is { } next ? new WallEnd(on + 1, across[on], next) : null;

        // True if the surface of the wall on face i meets the contact on the other face before that contact's end; there: at its end
        bool Stops(int i, out bool there)
        {
            there = false;
            FaceInterference contact = fd.Interference(2 - i);
            CommonPoint end = fd.Vertex(isfirst, 2 - i);

            // Where the contact doesn't leave its face by the edge at the vertex, OCCT ends the chamfer at the wall already
            if (contact.LineIndex() == 0 || !end.IsOnArc || !end.Arc().IsSame(OtherEdge(beside[1 - i], vtx, ending)!.Value))
            {
                return false;
            }
            Curve3D line = dStr.Curve(contact.LineIndex()).Curve();
            var surface = new FaceSurfaceAdaptor();
            surface.Initialize(across[i].Oriented(Forward), false);
            CurveAdaptor along = line.IsPeriodic ? new CurveAdaptor(line) : new CurveAdaptor(line, contact.FirstParameter(), contact.LastParameter());
            var nearest = new ExtPS(end.Point(), surface, _tolapp3d, _tolapp3d, ExtFlag_MIN);
            int index = nearest.NearestIndex();
            there = index != 0 && nearest.SquareDistance(index) <= _tolapp3d * _tolapp3d;
            Point2D onWall = new();
            double at = fd.Interference(i + 1).Parameter(isfirst);
            return !there && Update(surface, along, ref contact, ref end, ref onWall, isfirst, ref at);
        }

        bool Beside(Edge edge, Face face)
        {
            for (var it = new NCollection_List<Shape>.Iterator(_efMap[edge]); it.More(); it.Next())
            {
                if (it.Value().IsSame(face))
                {
                    return true;
                }
            }
            return false;
        }
    }

    // The one other edge of a face at a vertex of it; null where there are more, or it is a seam or degenerate
    private static Edge? OtherEdge(Face face, Vertex vtx, Edge than)
    {
        Edge? found = null;
        int seen = 0;
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            for (var ends = new Explorer(edge, ShapeKind.Vertex); ends.More(); ends.Next())
            {
                if (ends.Current().IsSame(vtx))
                {
                    seen++;
                    if (!edge.IsSame(than))
                    {
                        found = edge;
                    }
                }
            }
        }
        return seen == 2 && found is { } other && !Tool.Degenerated(other) ? other : null;
    }

    private Face? OtherFace(Edge edge, Face than)
    {
        Face? found = null;
        for (var it = new NCollection_List<Shape>.Iterator(_efMap[edge]); it.More(); it.Next())
        {
            if (!it.Value().IsSame(than))
            {
                if (found is { } other && !other.IsSame(it.Value()))
                {
                    return null;
                }
                found = ShapeCasts.Face(it.Value());
            }
        }
        return found;
    }

    // A face's orientation in the shape, as the faces round one of its edges are kept
    private Orientation FaceOrientation(Edge edge, Face face)
    {
        for (var it = new NCollection_List<Shape>.Iterator(_efMap[edge]); it.More(); it.Next())
        {
            if (it.Value().IsSame(face))
            {
                return it.Value().Orientation;
            }
        }
        return Forward;
    }
}
