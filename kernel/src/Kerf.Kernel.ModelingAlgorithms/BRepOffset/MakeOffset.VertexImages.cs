// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Offsets;

// Kerf: which vertices of the result a vertex became (decision 74003)
internal sealed partial class MakeOffset
{
    // Each vertex of the result with what the faces round it are the offsets of (a face, or the edge or vertex a round join
    // is about); null among them for a face the offset didn't make from one of these. Worked out when first asked
    private Dictionary<Shape, List<Shape?>>? _sourcesRound;

    /// <summary>
    /// The vertices of the result that <paramref name="v"/> (of the shape worked on) became: those where the offsets of the
    /// edges that meet at it end, at its end of them, and that lie on nothing but the offsets of what meets at it.
    /// </summary>
    /// <remarks>
    /// OCCT takes the first vertex it meets twice among the ends of those offset edges, and stops. A seam's offset is in its
    /// list twice, so both its ends are met twice, and the one first come to was taken, which could be the far end: a vertex
    /// tied to one the length of a cylinder away. Two arcs of one circle, or any two edges with both ends in common, have the
    /// same fault. Here an edge's offset is counted once, and its end is told by which way it runs. Where that can't be told
    /// and more than one vertex is left, none is given.
    /// </remarks>
    private void AppendVertexImages(in Shape v, NCollection_List<Shape> list)
    {
        if (!_analyse.HasAncestor(v))
        {
            return;
        }
        Dictionary<Shape, int> met = new(ShapeHasher.Instance);
        List<Shape> order = [];
        HashSet<Shape> round = new(ShapeHasher.Instance) { v };
        int edgesWithImages = 0;
        bool sure = true;
        foreach (Shape ancestor in new HashSet<Shape>(_analyse.Ancestors(v), ShapeHasher.Instance))
        {
            round.Add(ancestor);
            if (_analyse.HasAncestor(ancestor))
            {
                round.UnionWith(_analyse.Ancestors(ancestor));
            }
            if (!_initOffsetEdge.HasImage(ancestor))
            {
                continue;
            }
            HashSet<Shape> ends = OffsetEnds(ShapeCasts.Edge(ancestor), v, ref sure);
            if (ends.Count == 0)
            {
                continue;
            }
            edgesWithImages++;
            foreach (Shape end in ends)
            {
                if (!met.TryGetValue(end, out int times))
                {
                    order.Add(end);
                }
                met[end] = times + 1;
            }
        }
        // Where several of its edges have offsets, two of them must end there: one alone may have been cut by something else
        int enough = Math.Min(2, edgesWithImages);
        List<Shape> images = [.. order.Where(end => met[end] >= enough && SourcesRound(end).TrueForAll(s => s is not { } source || round.Contains(source)))];
        if (images.Count > 1 && !sure)
        {
            return;
        }
        foreach (Shape image in images)
        {
            list.Append(image);
        }
    }

    // The ends, in the result, of the edge's offset at the vertex's end of it: of all its pieces together, so not where one
    // piece meets the next. Both ends where the edge closes at the vertex, or where which is which can't be told (not sure)
    private HashSet<Shape> OffsetEnds(in Edge edge, in Shape v, ref bool sure)
    {
        HashSet<Shape> starts = new(ShapeHasher.Instance), stops = new(ShapeHasher.Instance), closed = new(ShapeHasher.Instance);
        NCollection_List<Shape> pieces = new();
        _initOffsetEdge.LastImage(edge, pieces);
        Exploration.Vertices(ShapeCasts.Edge(edge.AsShape().Oriented(Forward)), out Vertex first, out Vertex last);
        bool closes = first.IsDefault || last.IsDefault || first.IsSame(last);
        bool told = !closes;
        HashSet<Shape> seen = new(ShapeHasher.Instance);
        foreach (Shape kept in pieces)
        {
            Shape piece = InternalFinal(kept);
            if (piece.Type != ShapeKind.Edge || !_resMap.Contains(piece) || !seen.Add(piece))
            {
                continue;
            }
            Edge made = ShapeCasts.Edge(piece.Oriented(Forward));
            Exploration.Vertices(made, out Vertex from, out Vertex to);
            if (from.IsDefault || to.IsDefault)
            {
                continue;
            }
            if (from.IsSame(to))
            {
                closed.Add(from);
                continue;
            }
            bool along = true;
            if (!closes)
            {
                if (RunsAlong(edge, made) is { } same)
                {
                    along = same;
                }
                else
                {
                    told = false;
                }
            }
            starts.Add(along ? from : to);
            stops.Add(along ? to : from);
        }
        HashSet<Shape> begins = new(starts, ShapeHasher.Instance), finishes = new(stops, ShapeHasher.Instance);
        begins.ExceptWith(stops);
        finishes.ExceptWith(starts);
        HashSet<Shape> ends;
        if (told)
        {
            ends = first.IsSame(v) ? begins : finishes;
        }
        else
        {
            sure &= closes;
            ends = begins;
            ends.UnionWith(finishes);
        }
        ends.UnionWith(closed);
        // A closed edge whose offset closes in several pieces: any of their ends may be where it closed
        if (closes && ends.Count == 0 && starts.Count != 0)
        {
            ends = starts;
        }
        return ends;
    }

    // Whether an edge's offset runs the same way as it: by their directions at the offset's middle and the edge's point nearest
    // it. Null where they are too near square to say, or one has no curve in space
    private static bool? RunsAlong(in Edge edge, in Edge offset)
    {
        if (Tool.Degenerated(edge) || Tool.Degenerated(offset) || Tool.Curve(edge, out _, out _) is null || Tool.Curve(offset, out _, out _) is null)
        {
            return null;
        }
        EdgeCurveAdaptor source = new(edge), made = new(offset);
        made.D1(0.5 * (made.FirstParameter() + made.LastParameter()), out Point3D middle, out Vector3D way);
        const int Steps = 16;
        double from = source.FirstParameter(), step = (source.LastParameter() - from) / Steps, nearest = double.PositiveInfinity, at = from;
        for (int i = 0; i <= Steps; i++)
        {
            double distance = source.Value(from + i * step).DistanceTo(middle);
            if (distance < nearest)
            {
                (nearest, at) = (distance, from + i * step);
            }
        }
        source.D1(at, out _, out Vector3D direction);
        double dot = way.Dot(direction), size = way.Magnitude * direction.Magnitude;
        return size > 0 && Math.Abs(dot) > 0.1 * size ? dot > 0 : null;
    }

    // What the result's faces round a vertex of it are the offsets of
    private List<Shape?> SourcesRound(in Shape vertex)
    {
        if (_sourcesRound is null)
        {
            Dictionary<Shape, Shape> sourceOf = new(ShapeHasher.Instance);
            foreach (Shape root in _initOffsetFace.Roots())
            {
                if (!_initOffsetFace.HasImage(root))
                {
                    continue;
                }
                NCollection_List<Shape> images = new();
                _initOffsetFace.LastImage(root, images);
                foreach (Shape image in images)
                {
                    sourceOf.TryAdd(InternalFinal(image), root);
                }
            }
            _sourcesRound = new(ShapeHasher.Instance);
            for (Explorer faces = new(_offsetShape, ShapeKind.Face); faces.More(); faces.Next())
            {
                Shape? source = sourceOf.TryGetValue(faces.Current(), out Shape found) ? found : null;
                for (Explorer vertices = new(faces.Current(), ShapeKind.Vertex); vertices.More(); vertices.Next())
                {
                    if (!_sourcesRound.TryGetValue(vertices.Current(), out List<Shape?>? round))
                    {
                        _sourcesRound[vertices.Current()] = round = [];
                    }
                    round.Add(source);
                }
            }
        }
        return _sourcesRound.TryGetValue(vertex, out List<Shape?>? sources) ? sources : [];
    }
}
