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

    /// <summary>The ends of chamfered edges at walls, each with the faces its chamfer shouldn't pass all of: for the check after.</summary>
    internal readonly List<WalledEnd> _walledEnds = [];

    /// <summary>An end of a chamfered edge at one wall or two.</summary>
    internal readonly record struct WalledEnd(Edge Edge, Vertex End, Face[] Walls, bool Convex);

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
        Face[] beside = [.. _efMap[ending].Select(static f => ShapeCasts.Face(f))];
        if (beside.Length != 2 || beside[0].IsSame(beside[1]))
        {
            return null;
        }
        if (fd.IndexOfS2() > 0 && dStr.Shape(fd.IndexOfS2()).IsSame(beside[0]))
        {
            Array.Reverse(beside);
        }

        TypeOfConcavity own = ChFi3d.DefineConnectType(ending, beside[0], beside[1], 1.0e-5, true);
        if (own is not (TypeOfConcavity.Convex or TypeOfConcavity.Concave))
        {
            return null;
        }
        TypeOfConcavity turned = own == TypeOfConcavity.Convex ? TypeOfConcavity.Concave : TypeOfConcavity.Convex;
        var across = new Face[2];
        var sides = new Edge[2];
        var walls = new bool[2];
        for (int i = 0; i < 2; i++)
        {
            if (OtherEdge(beside[i], vtx, ending) is not { } side || OtherFace(side, beside[i]) is not { } face)
            {
                return null;
            }
            (sides[i], across[i]) = (side, face);
            walls[i] = ChFi3d.DefineConnectType(side, beside[i], face, 1.0e-5, true) == turned;
        }
        if (!(walls[0] || walls[1]))
        {
            return null;
        }
        _walledEnds.Add(new WalledEnd(ending, vtx, [.. across.Where((_, i) => walls[i])], own == TypeOfConcavity.Convex));

        if (fd.IndexOfS1() <= 0 || fd.IndexOfS2() <= 0 || !dStr.Shape(fd.IndexOfS1()).IsSame(beside[0]) || !dStr.Shape(fd.IndexOfS2()).IsSame(beside[1]))
        {
            return null; // the chamfer has already run on to another face
        }
        for (int i = 0; i < 2; i++)
        {
            CommonPoint contact = fd.Vertex(isfirst, i + 1);
            if (walls[i] && !(contact.IsOnArc && contact.Arc().IsSame(sides[i])))
            {
                return null;
            }
        }

        // One face at the end is OCCT's own case
        if (across[0].IsSame(across[1]))
        {
            return null;
        }

        // Between two walls the chamfer stops at the facing one, which the edge runs into most squarely (the owner's ruling),
        // whatever the chamfer's lengths
        int facing = walls[0] && walls[1] ? Facing() : walls[0] ? 0 : 1;

        // Where its surface doesn't cut the contact on the other face short, each contact ends at the foot of its own wall already, and
        // OCCT's end between them stands. Never the other wall: at a slant to the edge, it can end the chamfer many times its width short
        return ShortensContact(facing) && OtherEdge(across[facing], vtx, sides[facing]) is { } next
            ? new WallEnd(facing + 1, across[facing], next) : null;

        // The wall whose normal at the vertex is nearest the edge's direction there. Where the two are equally so, the one the cut meets (the
        // owner's ruling): each contact comes to the wall on its own face, and that wall's plane is the one that goes nearest to where the other contact does so
        // too. The front of a column that comes to a point at the edge's end bounds nothing the chamfer takes: its plane, carried on
        // into the part, would end the chamfer short of the column. Where that is equal too (two walls of a nook leaning 0.3, one towards
        // the edge and one away), the one the contact on the other face comes to first; and where they're that equally too (the end is its
        // own mirror image), the one on the first of the edge's faces going round it clockwise, seen along the edge out of its end.
        // All of them the shape's own: not the chamfer's lengths, nor the order of faces or edges
        int Facing()
        {
            const double Equal = 1e-6;
            new EdgeCurveAdaptor(ending).D1(Tool.Parameter(vtx, ending), out Point3D _, out Vector3D along);
            along = along.Multiplied((Exploration.FirstVertex(ending).IsSame(vtx) ? -1 : 1) / along.Magnitude);
            Vector3D[] outward = [Normal(beside[0]), Normal(beside[1])], wall = [Normal(across[0]), Normal(across[1])];
            double squarely = Math.Abs(along.Dot(wall[0])) - Math.Abs(along.Dot(wall[1]));
            if (Math.Abs(squarely) > Equal)
            {
                return squarely > 0 ? 0 : 1;
            }
            double nearer = Math.Abs(Meets(1, 0) - Meets(0, 0)) - Math.Abs(Meets(0, 1) - Meets(1, 1));
            if (Math.Abs(nearer) > Equal)
            {
                return nearer > 0 ? 0 : 1;
            }
            double further = Meets(1, 0) - Meets(0, 1);
            if (Math.Abs(further) > Equal)
            {
                return further > 0 ? 0 : 1;
            }
            return along.Dot(outward[0].Cross(outward[1])) > 0 ? 0 : 1;

            // How far out along the edge from its end a line beside it on face j meets the plane of the wall on face i, for each unit
            // it is from the edge
            double Meets(int i, int j)
            {
                Vector3D into = along.Cross(outward[j]);
                if (into.Dot(outward[1 - j]) > 0 == (own == TypeOfConcavity.Convex))
                {
                    into = into.Reversed();
                }
                return -into.Dot(wall[i]) / along.Dot(wall[i]);
            }
        }

        // A face's outward normal at the vertex; none (zero) where its surface has none there
        Vector3D Normal(Face face)
        {
            var surface = new FaceSurfaceAdaptor();
            surface.Initialize(ShapeCasts.Face(face.Oriented(Forward)), false);
            Point2D at = Tool.Parameters(vtx, face);
            surface.D1(at.X, at.Y, out Point3D _, out Vector3D u, out Vector3D v);
            Vector3D normal = u.Cross(v);
            double size = normal.Magnitude;
            if (!(size > 0))
            {
                return new Vector3D(0, 0, 0);
            }
            return normal.Multiplied((FaceOrientation(OtherEdge(face, vtx, ending) ?? ending, face) == Reversed ? -1 : 1) / size);
        }

        // Whether the contact on the other face meets the surface of the wall on face i before that contact's end
        bool ShortensContact(int i)
        {
            FaceInterference contact = fd.Interference(2 - i);
            CommonPoint end = fd.Vertex(isfirst, 2 - i);

            // Where the contact doesn't leave its face by the edge at the vertex, OCCT ends the chamfer at the wall already
            if (contact.LineIndex() == 0 || !end.IsOnArc || !end.Arc().IsSame(sides[1 - i]))
            {
                return false;
            }
            Curve3D line = dStr.Curve(contact.LineIndex()).Curve();
            var surface = new FaceSurfaceAdaptor();
            surface.Initialize(across[i].Oriented(Forward), false);
            var along = new CurveAdaptor(line, contact.FirstParameter(), contact.LastParameter()); // a circle's too: past its end isn't short of it
            var nearest = new ExtPS(end.Point(), surface, _tolapp3d, _tolapp3d, ExtFlag_MIN);
            int index = nearest.NearestIndex();
            if (index != 0 && nearest.SquareDistance(index) <= _tolapp3d * _tolapp3d)
            {
                // It ends on it already. OCCT's end is right where the wall's next edge at the vertex is the one its two end faces share;
                // with another face between them it runs on through that one, and ending it here is refused as invalid in some shapes: it
                // stands, and the check after says so
                return false;
            }
            // The side of the wall's surface the edge runs out to at the vertex: along its normal, or against it. None where that's a cone's tip, or along the edge
            double squarely = 0;
            bool isOwnSide = false;
            if (index != 0)
            {
                new EdgeCurveAdaptor(ending).D1(Tool.Parameter(vtx, ending), out Point3D _, out Vector3D course);
                Point2D at0 = Tool.Parameters(vtx, across[i]);
                surface.D1(at0.X, at0.Y, out Point3D _, out Vector3D u0, out Vector3D v0);
                nearest.Point(index).Parameter(out double footU, out double footV);
                surface.D1(footU, footV, out Point3D foot, out Vector3D u1, out Vector3D v1);
                Vector3D here = u0.Cross(v0), there = u1.Cross(v1);
                squarely = (Exploration.FirstVertex(ending).IsSame(vtx) ? -1 : 1) * course.Dot(here) / (course.Magnitude * here.Magnitude);
                isOwnSide = Math.Abs(squarely) > 1e-6 && squarely * new Vector3D(foot, end.Point()).Dot(there) < 0;
            }
            Point3D ended = end.Point();
            Point2D onWall = new();
            double at = fd.Interference(i + 1).Parameter(isfirst);
            // Nor is it cut short where all of it would go
            if (!Update(surface, along, ref contact, ref end, ref onWall, isfirst, ref at)
                || !(end.Point().DistanceTo(line.Value(isfirst ? contact.LastParameter() : contact.FirstParameter())) > _tolapp3d))
            {
                return false;
            }
            if (!isOwnSide)
            {
                return true;
            }
            // It ends on the edge's own side of the wall's surface. Where it goes out through that surface before its end, it came to the wall and ran on
            // past the far side of what the wall belongs to, as of a post thinner than the contact runs on. Where it comes in there, or its curve goes out
            // only past its end, that is elsewhere, as at the edge's other end, or further round a rounded end's whole cylinder: it never came to the wall
            along.D1(at, out Point3D through, out Vector3D onward);
            surface.D1(onWall.X, onWall.Y, out Point3D _, out Vector3D u2, out Vector3D v2);
            double way = isfirst ? -1 : 1;
            return way * onward.Dot(new Vector3D(through, ended)) > _tolapp3d * onward.Magnitude && way * squarely * onward.Dot(u2.Cross(v2)) > 0;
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
