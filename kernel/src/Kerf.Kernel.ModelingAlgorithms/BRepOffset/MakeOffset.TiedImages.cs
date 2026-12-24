// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;

namespace Kerf.Engine.Offsets;

// Kerf: which edge or vertex of the result stands for one the offset binds no image to (decision 74003). A round join
// intersects the offsets of the faces beside a concave edge (any edge, for a solid's offset inwards that is convex), and
// makes a new edge there that OCCT names from nothing, calling the old one deleted
internal sealed partial class MakeOffset
{
    // Whether the last edge asked of has the offsets of its two faces meeting in the result, but not in one edge alone
    private bool _edgeUnsure;

    // The faces of the result each source face became, and the edges round a face; worked out when first asked
    private Dictionary<Shape, List<Shape>>? _facesFrom;
    private readonly Dictionary<Shape, HashSet<Shape>> _edgesRound = new(ShapeHasher.Instance);

    /// <summary>
    /// The edge of the result that stands for <paramref name="edge"/> (of the shape worked on): the one edge the offsets of its
    /// two faces share, where those faces share no other edge. Never by position. Where they share several, on either side,
    /// none is given, and <see cref="IsDeleted"/> doesn't call the edge deleted.
    /// </summary>
    private void AppendTiedEdge(in Shape edge, NCollection_List<Shape> list)
    {
        _edgeUnsure = false;
        if (!_analyse.HasAncestor(edge) || Tool.Degenerated(ShapeCasts.Edge(edge)))
        {
            return;
        }
        List<Shape> beside = [.. new HashSet<Shape>(_analyse.Ancestors(edge), ShapeHasher.Instance).Where(static s => s.Type == ShapeKind.Face)];
        if (beside.Count != 2)
        {
            return;
        }
        List<Shape> shared = [.. EdgesOf(FacesFrom(beside[0])).Where(EdgesOf(FacesFrom(beside[1])).Contains)];
        if (shared.Count == 0)
        {
            return;
        }
        if (shared.Count == 1 && EdgesOf([beside[0]]).Count(EdgesOf([beside[1]]).Contains) == 1)
        {
            list.Append(shared[0]);
        }
        else
        {
            _edgeUnsure = true;
        }
    }

    private List<Shape> FacesFrom(in Shape face)
    {
        SourcesRound(face);
        Shape source = _facePlanfaceMap.TryGetValue(face, out Shape planar) ? planar : face;
        return _facesFrom!.TryGetValue(source, out List<Shape>? faces) ? faces : [];
    }

    // The edges of the faces together, a seam or a degenerated edge of one not among them
    private HashSet<Shape> EdgesOf(List<Shape> faces)
    {
        if (faces.Count == 1)
        {
            return EdgesRound(faces[0]);
        }
        HashSet<Shape> all = new(ShapeHasher.Instance);
        foreach (Shape face in faces)
        {
            all.UnionWith(EdgesRound(face));
        }
        return all;
    }

    private HashSet<Shape> EdgesRound(in Shape face)
    {
        if (!_edgesRound.TryGetValue(face, out HashSet<Shape>? edges))
        {
            _edgesRound[face] = edges = new(ShapeHasher.Instance);
            for (Explorer each = new(face, ShapeKind.Edge); each.More(); each.Next())
            {
                if (!Tool.Degenerated(ShapeCasts.Edge(each.Current())))
                {
                    edges.Add(each.Current());
                }
            }
        }
        return edges;
    }

    // The vertex of the result that stands for v, where its faces settle it: the one vertex where the offsets of all of them
    // meet, no other vertex of the shape having them all; or where its edges do: the one vertex the edges standing for them
    // share, the edges themselves sharing v alone. Meeting is set where the faces' offsets meet at all
    private Shape? TiedVertex(in Shape v, HashSet<Shape> round, out bool meeting)
    {
        SourcesRound(v);
        List<Shape> all = [.. _sourcesRound!.Keys.Where(end => AllMeet(end, round))];
        // A corner of four faces or more can come apart into several, each where three of them meet
        meeting = all.Count != 0 || (round.Count(static s => s.Type == ShapeKind.Face) > 3
            && _sourcesRound.Values.Any(there => round.Count(s => s.Type == ShapeKind.Face && there.Exists(t => t is { } u && u.IsSame(s))) > 2));
        if (all.Count == 1 && VerticesSharedBy([.. round.Where(static s => s.Type == ShapeKind.Face)]) == 1)
        {
            return all[0];
        }
        HashSet<Shape>? ends = null, own = null;
        int tied = 0;
        foreach (Shape edge in round.Where(static s => s.Type == ShapeKind.Edge))
        {
            NCollection_List<Shape> images = new();
            if (_initOffsetEdge.HasImage(edge))
            {
                _initOffsetEdge.LastImage(edge, images);
                for (NCollection_List<Shape>.Iterator it = new(images); it.More(); it.Next())
                {
                    it.ChangeValue() = InternalFinal(it.Value());
                }
                InternalKeepPresent(images);
            }
            if (images.IsEmpty())
            {
                AppendTiedEdge(edge, images);
            }
            if (images.Extent() != 1 || images.First().Type != ShapeKind.Edge)
            {
                continue;
            }
            tied++;
            Intersect(ref ends, images.First());
            Intersect(ref own, edge);
        }
        return tied > 1 && own!.Count == 1 && ends!.Count == 1 ? ends.First() : null;

        static void Intersect(ref HashSet<Shape>? into, in Shape edge)
        {
            HashSet<Shape> vertices = new(ShapeHasher.Instance);
            for (Explorer each = new(edge, ShapeKind.Vertex); each.More(); each.Next())
            {
                vertices.Add(each.Current());
            }
            if (into is null)
            {
                into = vertices;
            }
            else
            {
                into.IntersectWith(vertices);
            }
        }
    }

    // How many vertices all of the faces have
    private static int VerticesSharedBy(List<Shape> faces)
    {
        HashSet<Shape>? shared = null;
        foreach (Shape face in faces)
        {
            HashSet<Shape> vertices = new(ShapeHasher.Instance);
            for (Explorer each = new(face, ShapeKind.Vertex); each.More(); each.Next())
            {
                vertices.Add(each.Current());
            }
            if (shared is null)
            {
                shared = vertices;
            }
            else
            {
                shared.IntersectWith(vertices);
            }
        }
        return shared?.Count ?? 0;
    }
}
