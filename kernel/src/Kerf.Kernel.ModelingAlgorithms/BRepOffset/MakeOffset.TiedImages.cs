// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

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

    // What each face of the result is the offset of, and the faces beside each of its edges (a seam's face twice)
    private Dictionary<Shape, Shape>? _sourceOfFace;
    private Dictionary<Shape, List<Shape>>? _facesBeside;
    private readonly Dictionary<Shape, HashSet<Shape>> _edgesRound = new(ShapeHasher.Instance);

    /// <summary>
    /// The edge of the result that stands for <paramref name="edge"/> (of the shape worked on): the one edge the offsets of its
    /// two faces share, where those faces share no other edge and the edge lies in the same place along both (<see cref="SamePlace"/>):
    /// one shared edge before and one after needn't be the same corner. Never by position. Where it can't be told so, none is
    /// given, and <see cref="IsDeleted"/> doesn't call the edge deleted.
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
        if (shared.Count == 1 && EdgesOf([beside[0]]).Count(EdgesOf([beside[1]]).Contains) == 1
            && SamePlace(edge, shared[0], beside))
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
        if (all.Count == 1 && VerticesSharedBy([.. round.Where(static s => s.Type == ShapeKind.Face)]) == 1 && SameCorner(v, all[0], round))
        {
            return all[0];
        }
        HashSet<Shape>? ends = null, own = null;
        int tied = 0;
        List<(Shape Edge, Shape Image)> pairs = [];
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
            pairs.Add((edge, images.First()));
            Intersect(ref ends, images.First());
            Intersect(ref own, edge);
        }
        if (tied < 2 || own!.Count != 1 || ends!.Count != 1)
        {
            return null;
        }
        Shape found = ends.First(), at = v;
        // The two edges could share their other ends alone, once something else has cut this corner off
        return pairs.TrueForAll(p => SameEnd(p.Edge, p.Image, at, found)) ? found : null;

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

    // One passage of a face's boundary through a vertex: the edge that comes in and the one that goes out, the face taken forward
    private readonly record struct Passage(Shape In, Shape Out);

    // How the face's boundary passes through the vertex; null where it does so more than once, or not at all
    private static Passage? PassageOf(in Shape face, in Shape vertex)
    {
        Shape? into = null, away = null;
        for (Explorer each = new(face.Oriented(Forward), ShapeKind.Edge); each.More(); each.Next())
        {
            Edge edge = ShapeCasts.Edge(each.Current());
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            Exploration.Vertices(edge, out Vertex first, out Vertex last, true);
            if (!last.IsDefault && last.IsSame(vertex))
            {
                if (into is not null)
                {
                    return null;
                }
                into = edge;
            }
            if (!first.IsDefault && first.IsSame(vertex))
            {
                if (away is not null)
                {
                    return null;
                }
                away = edge;
            }
        }
        return into is { } i && away is { } o ? new Passage(i, o) : null;
    }

    // Whether what lies across an edge of the result from a face is what lay across an edge of the shape worked on from the face
    // it was made of, at the vertex: the offset of the same face, the round about that very edge or vertex, or, where an opening
    // was, what the opening left. Given the other end of an edge, also what else met at the vertex and not there: where convex
    // and concave edges meet, the round about the corner's third edge reaches the face
    private bool SameAcross(in Shape before, in Shape face, in Shape after, in Shape made, in Shape vertex, Shape? otherEnd = null)
    {
        Shape from = face;
        Shape? across = _analyse.HasAncestor(before)
            ? _analyse.Ancestors(before).Where(s => s.Type == ShapeKind.Face && !s.IsSame(from)).Select(static s => (Shape?)s).FirstOrDefault() : null;
        Shape image = made;
        Shape? beyond = _facesBeside!.TryGetValue(after, out List<Shape>? beside)
            ? beside.Where(s => !s.IsSame(image)).Select(static s => (Shape?)s).FirstOrDefault() : null;
        if (beyond is not { } other)
        {
            // A seam before and after, or an open shell's border before and after
            return across is null && beside is not null && _analyse.HasAncestor(before)
                && beside.Count > 1 == _analyse.Ancestors(before).Extent() > 1;
        }
        Shape? source = _sourceOfFace!.TryGetValue(other, out Shape found) ? found : null;
        if (source is { } s)
        {
            if (s.IsSame(before) || s.IsSame(vertex) || (otherEnd is { } far && Has(s, vertex) && !Has(s, far)))
            {
                return true;
            }
            if (across is { } a)
            {
                return s.IsSame(a) || (_facePlanfaceMap.TryGetValue(a, out Shape planar) && s.IsSame(planar));
            }
        }
        return across is null && (source is not { } cap || _faces.Contains(cap));
    }

    private static bool Has(in Shape shape, in Shape vertex)
    {
        for (Explorer each = new(shape, ShapeKind.Vertex); each.More(); each.Next())
        {
            if (each.Current().IsSame(vertex))
            {
                return true;
            }
        }
        return false;
    }

    // The one face among those a source face became that has the sub-shape
    private Shape? MadeWith(in Shape face, in Shape part)
    {
        Shape? only = null;
        foreach (Shape made in FacesFrom(face))
        {
            for (Explorer each = new(made, part.Type); each.More(); each.Next())
            {
                if (each.Current().IsSame(part))
                {
                    if (only is not null)
                    {
                        return null;
                    }
                    only = made;
                    break;
                }
            }
        }
        return only;
    }

    // The edge as the face taken forward has it; null for a seam, which it has twice
    private static Edge? InFace(in Shape face, in Shape edge)
    {
        Edge? found = null;
        for (Explorer each = new(face.Oriented(Forward), ShapeKind.Edge); each.More(); each.Next())
        {
            if (each.Current().IsSame(edge))
            {
                if (found is not null)
                {
                    return null;
                }
                found = ShapeCasts.Edge(each.Current());
            }
        }
        return found;
    }

    /// <summary>
    /// Whether an edge of the result lies where <paramref name="edge"/> did along both its faces: going round each face, the edge
    /// before and the edge after must lead to what they led to, at both ends. Where nothing met at one end alone tells the ends
    /// apart, and for a closed edge, which has none, the edge must also run the same way round.
    /// </summary>
    private bool SamePlace(in Shape edge, in Shape image, List<Shape> beside)
    {
        bool along = true, told = false;
        foreach (Shape face in beside)
        {
            if (MadeWith(face, image) is not { } made || InFace(face, edge) is not { } before || InFace(made, image) is not { } after)
            {
                return false;
            }
            Exploration.Vertices(before, out Vertex first, out Vertex last, true);
            Exploration.Vertices(after, out Vertex start, out Vertex stop, true);
            if (first.IsDefault || last.IsDefault || start.IsDefault || stop.IsDefault || first.IsSame(last) != start.IsSame(stop))
            {
                return false;
            }
            along &= RunsAlong(before, after) is { } same && same == (before.AsShape().Orientation == after.AsShape().Orientation);
            if (first.IsSame(last))
            {
                continue;
            }
            if (PassageOf(face, first) is not { } atFirst || PassageOf(face, last) is not { } atLast
                || PassageOf(made, start) is not { } atStart || PassageOf(made, stop) is not { } atStop
                || !Corresponds(atFirst.In, atStart.In, first, last) || !Corresponds(atLast.Out, atStop.Out, last, first))
            {
                return false;
            }
            told |= !Corresponds(atLast.Out, atStart.In, last, first) && !Corresponds(atFirst.In, atStop.Out, first, last);

            // The round about an edge between the same two vertices, this one or another, reaches the face at both ends
            bool Corresponds(in Shape was, in Shape now, Shape end, Shape far) =>
                SameAcross(was, face, now, made, end, far)
                || (_facesBeside!.TryGetValue(now, out List<Shape>? across)
                    && across.Exists(s => !s.IsSame(made) && _sourceOfFace!.TryGetValue(s, out Shape source) && source.Type == ShapeKind.Edge
                                          && Has(source, end) && Has(source, far)));
        }
        return told || along;
    }

    // Whether the offsets of the vertex's faces meet at the end in the order the faces do at the vertex: a mirrored corner of the
    // same faces isn't it
    private bool SameCorner(in Shape v, in Shape end, HashSet<Shape> round)
    {
        foreach (Shape face in round)
        {
            if (face.Type != ShapeKind.Face)
            {
                continue;
            }
            if (MadeWith(face, end) is not { } made || PassageOf(face, v) is not { } was || PassageOf(made, end) is not { } now
                || !SameAcross(was.In, face, now.In, made, v) || !SameAcross(was.Out, face, now.Out, made, v))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the end is at the end of the edge's image that the vertex is of the edge, along one of its faces
    private bool SameEnd(in Shape edge, in Shape image, in Shape v, in Shape end)
    {
        foreach (Shape face in _analyse.Ancestors(edge))
        {
            if (face.Type != ShapeKind.Face || MadeWith(face, image) is not { } made || InFace(face, edge) is not { } before || InFace(made, image) is not { } after)
            {
                continue;
            }
            Exploration.Vertices(before, out Vertex first, out Vertex last, true);
            Exploration.Vertices(after, out Vertex start, out Vertex stop, true);
            return first.IsSame(last) || start.IsSame(stop) || first.IsSame(v) == start.IsSame(end);
        }
        return false;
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
