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
/// back over that one: a spur, and an invalid solid with the right surfaces. For the boss's foot, whose round ends on the bar's side,
/// the contact on the wall ends on the smooth edge carried on past the vertex; OCCT ended that round where its other contact leaves
/// the bar's top, and filled the rest with a patch that folds.
/// </remarks>
internal abstract partial class FilletBuilderBase
{
    // End: the face at the end. Edge: the smooth edge between it and the face opposite. At: where on the edge's curve the contact on that face
    // crosses it. Past: beyond the vertex, on the edge's line carried on, not within the edge
    private readonly record struct TangentEnd(Face End, Edge Edge, double At, double OnContact, Point3D Point, bool Past);

    // The end where one contact leaves its face by an edge of the end face and the other crosses the smooth edge between the end face and the
    // other face beside the rounded edge. Short of the vertex, that contact's end is set there, as OCCT sets one that leaves its face by an
    // edge, and the vertex goes. Null where the end isn't so
    private TangentEnd? EndsOnTangentEdge(Vertex vtx, Spine spine, SurfData data, bool isfirst)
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
        double from = contact.FirstParameter(), to = contact.LastParameter(), spare = 0.5 * (to - from);
        Curve3D line = dStr.Curve(contact.LineIndex()).Curve();
        CurveAdaptor along = line.IsPeriodic ? new CurveAdaptor(line)
            : new CurveAdaptor(line, Math.Max(from - (isfirst ? spare : 0), line.FirstParameter), Math.Min(to + (isfirst ? 0 : spare), line.LastParameter));
        var edge = new EdgeCurveAdaptor(side);
        double first = edge.FirstParameter(), last = edge.LastParameter(), atVertex = Tool.Parameter(vtx, side);
        Curve3D own = Tool.Curve(side, out double _, out double _);
        own = own is TrimmedCurve3D trimmed ? trimmed.BasisCurve : own;
        double reach = own is LineCurve3D ? 4 * Math.Max(last - first, data.Vertex(isfirst, inAir).Point().DistanceTo(Tool.Pnt(vtx))) : 0;
        bool startsAtVertex = atVertex - first < last - atVertex;
        var carried = new CurveAdaptor(own, startsAtVertex ? first - reach : first, startsAtVertex ? last : last + reach);
        var crossing = new ExtCC(along, carried);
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

        // Clear of the edge's vertices
        double at = onEdge.Parameter();
        Point3D point = onEdge.Value();
        bool past = startsAtVertex ? at < first : at > last;
        if (point.DistanceTo(Tool.Pnt(vtx)) <= tolerance || (!past && (at <= first || at >= last || point.DistanceTo(edge.Value(startsAtVertex ? last : first)) <= tolerance)))
        {
            return null;
        }
        var found = new TangentEnd(end, side, at, onLine.Parameter(), point, past);
        if (past)
        {
            if (!LiesOn(found, vtx, over, tolerance) || !LiesOn(found, vtx, end, tolerance))
            {
                return null;
            }
            _tangentEnds.Add(vtx);
            return found;
        }

        // The part of the edge between the vertex and the point goes
        ref CommonPoint reached = ref data.ChangeVertex(isfirst, inAir);
        reached.SetArc(tolerance, side, at, startsAtVertex ? Forward : Reversed);
        reached.SetPoint(point);
        contact.SetParameter(onLine.Parameter(), isfirst);
        _tangentEnds.Add(vtx);
        return found;
    }

    // Whether a last piece of a fillet is only the ball rolling on over the face the fillet ends at, about the edge or vertex where its other
    // contact stopped (decision 88706)
    private bool RunsOnEnd(SurfData data, Face end)
    {
        int over = data.IndexOfS1() == 0 ? data.IndexOfS2() : data.IndexOfS2() == 0 ? data.IndexOfS1() : 0;
        return over > 0 && _ds.ChangeDS().Shape(over) is { IsDefault: false, Type: ShapeKind.Face } face && face.IsSame(end);
    }

    // The vertices where an end was settled so
    private readonly HashSet<Shape> _tangentEnds = new(ShapeHasher.Instance);

    /// <summary>Whether an end was settled on a smooth edge (decision 88701).</summary>
    internal bool SettledTangentEnds => _tangentEnds.Count > 0;

    /// <summary>Whether an end was settled so, or closed at a vertex where the edge turns smooth (decision 88705): ends OCCT failed at, so that
    /// what is beside the edges between them is left to be looked at (decision 88709).</summary>
    internal bool SettledEnds => _tangentEnds.Count > 0 || _closedSmoothEnds;

    private bool _closedSmoothEnds;

    /// <summary>Whether a rounded edge ends where a face beside it runs smoothly into another, and that end wasn't settled so, or another
    /// rounded edge ends there too: OCCT's end there is a guess, which can be valid and wrong (decision 88703).</summary>
    internal bool LeftTangentEnds() => LeftTangentEnds(1);

    /// <summary>Whether two rounded edges or more end at such a vertex.</summary>
    internal bool SharedTangentEnds() => LeftTangentEnds(2);

    private bool LeftTangentEnds(int least)
    {
        for (int i = 1; i <= _vDataMap.Extent(); i++)
        {
            Vertex vtx = _vDataMap.FindKey(i);
            if (_vDataMap[i].Extent() < least)
            {
                continue;
            }
            int stripes = 0;
            bool smooth = false;
            var seen = new HashSet<Stripe>(ReferenceEqualityComparer.Instance);
            for (var it = new NCollection_List<Stripe>.Iterator(_vDataMap[i]); it.More(); it.Next())
            {
                Stripe stripe = it.Value();
                Spine spine = stripe.Spine();
                EndAt(vtx, stripe, seen, out bool isfirst);
                Edge ending = spine.Edges(isfirst ? 1 : spine.EdgeCount);
                if (EndsSmooth(ending, vtx))
                {
                    continue; // where the edge itself turns smooth the round comes to nothing, and OCCT closes it there right
                }
                stripes++;
                for (var there = new NCollection_List<Shape>.Iterator(_veMap[vtx]); there.More() && !smooth; there.Next())
                {
                    Edge edge = ShapeCasts.Edge(there.Value());
                    for (var beside = new NCollection_List<Shape>.Iterator(_efMap[ending]); beside.More() && !smooth && !edge.IsSame(ending) && !Tool.Degenerated(edge); beside.Next())
                    {
                        Face over = ShapeCasts.Face(beside.Value());
                        smooth = Bounds(edge, over) && OtherFace(edge, over) is { } next && ChFi3d.IsTangentFaces(edge, over, next);
                    }
                }
            }
            if (smooth && stripes >= least && (stripes > 1 || !_tangentEnds.Contains(vtx)))
            {
                return true;
            }
        }
        return false;
    }

    // Whether an edge is one of a face's
    private bool Bounds(Edge edge, Face face)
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

    // Where the two faces beside a rounded edge turn tangent at its end, as a boss's foot over a round that ends beside the boss, the round
    // closes to a point at the vertex. OCCT closes it where its walk comes to the vertex exactly; a walk that stopped a hair short (1e-4 on a boss of 8) had
    // its end filled with a patch, and failed. Contacts within a hundred tolerances of the vertex are taken there, and the vertex holds them
    private void CloseSmoothEnd(Vertex vtx, Spine spine, SurfData data, bool isfirst)
    {
        ref CommonPoint one = ref data.ChangeVertex(isfirst, 1), two = ref data.ChangeVertex(isfirst, 2);
        Point3D at = Tool.Pnt(vtx);
        double off = Math.Max(one.Point().DistanceTo(at), two.Point().DistanceTo(at));
        if ((one.IsVertex && two.IsVertex) || off > 100 * _tolapp3d || !EndsSmooth(spine.Edges(isfirst ? 1 : spine.EdgeCount), vtx))
        {
            return;
        }
        Close(ref one);
        Close(ref two);
        _closedSmoothEnds = true;

        void Close(ref CommonPoint contact)
        {
            contact.SetVertex(vtx);
            contact.SetPoint(at);
            contact.SetTolerance(Math.Max(contact.Tolerance(), off));
        }
    }

    // Whether the two faces beside an edge are tangent at its end
    private bool EndsSmooth(Edge edge, Vertex at)
    {
        var normals = new List<Vector3D>();
        for (var it = new NCollection_List<Shape>.Iterator(_efMap[edge]); it.More(); it.Next())
        {
            Face face = ShapeCasts.Face(it.Value());
            if (Tool.CurveOnSurface(edge, face, out double _, out double _) is not { } curve || Tool.Surface(face) is not { } surface)
            {
                return false;
            }
            Point2D uv = curve.Value(Tool.Parameter(at, edge));
            surface.D1(uv.X, uv.Y, out Point3D _, out Vector3D du, out Vector3D dv);
            normals.Add(du.Cross(dv));
        }
        return normals.Count == 2 && normals[0].Cross(normals[1]).Magnitude <= 1e-2 * normals[0].Magnitude * normals[1].Magnitude;
    }

    // Whether the edge carried on to the contact's end stays on a face's surface, by its curve there carried on
    private static bool LiesOn(TangentEnd end, Vertex vtx, Face face, double tolerance)
    {
        if (Tool.CurveOnSurface(end.Edge, face, out double _, out double _) is not { } curve || Basis(curve) is not LineCurve2D on
            || Tool.Surface(face) is not { } surface)
        {
            return false;
        }
        Curve3D line = Tool.Curve(end.Edge, out double _, out double _);
        double from = Tool.Parameter(vtx, end.Edge);
        for (int i = 0; i <= 8; i++)
        {
            double t = from + (end.At - from) * i / 8;
            Point2D uv = on.Value(t);
            if (surface.Value(uv.X, uv.Y).DistanceTo((line is TrimmedCurve3D trimmed ? trimmed.BasisCurve : line).Value(t)) > tolerance)
            {
                return false;
            }
        }
        return true;
    }

    private static Curve2D Basis(Curve2D curve) => curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve;

    // The contact in the air ended past the vertex, as IntersUpdateOnSame ends one on the end face's surface
    private static bool EndPastVertex(TangentEnd end, bool isfirst, ref FaceInterference contact, ref CommonPoint reached, ref Point2D onEnd, ref double at)
    {
        at = end.OnContact;
        contact.SetParameter(at, isfirst);
        reached.SetPoint(end.Point);
        onEnd = Basis(Tool.CurveOnSurface(end.Edge, end.End, out double _, out double _)).Value(end.At);
        return true;
    }

    // The smooth edge carried on from the vertex to the contact's end, and its curves on the two faces, from the vertex on
    private static (Curve3D, Curve2D, Curve2D) CarriedOn(TangentEnd end, Vertex vtx, Face over, Face onto)
    {
        double from = Tool.Parameter(vtx, end.Edge), to = end.At;
        Curve3D line = Tool.Curve(end.Edge, out double _, out double _);
        line = line is TrimmedCurve3D trimmed ? trimmed.BasisCurve : line;
        Curve2D on1 = Basis(Tool.CurveOnSurface(end.Edge, over, out double _, out double _)), on2 = Basis(Tool.CurveOnSurface(end.Edge, onto, out double _, out double _));
        if (to < from)
        {
            (from, to) = (line.ReversedParameter(from), line.ReversedParameter(to));
            (line, on1, on2) = (line.Reversed(), on1.Reversed(), on2.Reversed());
        }
        return (new TrimmedCurve3D(line, from, to), new TrimmedCurve2D(on1, from, to), new TrimmedCurve2D(on2, from, to));
    }
}
