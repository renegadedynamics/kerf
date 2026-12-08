// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
// A Kerf addition, not a port: the points of a mesh shared by its faces through the shape's topology (decisions 2191 and
// 2704), for the public mesh (MeshExtraction) and the mesh writers (ProductMesh) alike.

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Meshing;

/// <summary>
/// The points of a mesh, each once, with each face's nodes mapped to them by the shape's topology: a vertex is one point,
/// and so is each inner node of an edge's polygon, whichever faces meet there; the other nodes are their face's own.
/// </summary>
/// <remarks>
/// <para>
/// The mesher discretises each edge once, and each face's triangulation holds the edge's polygon as indices into its own
/// nodes. But each face keeps its nodes in its own frame, so the faces either side of an edge give the same point through
/// different placements, which round differently in the last digits (Swarf's request 47: 1.1e-15 and 1.8e-15 for a
/// point on z = 0 once a Join of moved parts is turned). Here a shared point is worked out once, from the first face
/// meeting it, and every face's node of it is that point: the same numbers, whatever reads them.
/// </para>
/// <para>
/// A seam's two sides and a degenerate edge's nodes (a cone's apex, a sphere's pole) become one point each. An edge
/// whose polygon has a different number of nodes in another face keeps that face's inner nodes apart, as the mesher
/// gives one polygon for all of an edge's faces and anything else is not the same discretisation. Each point is placed
/// by its face's placement, then by <c>last</c> (the meshed shape's own placement, applied once, after meshing).
/// </para>
/// </remarks>
/// <param name="last">The placement applied to every point after its face's; null for none.</param>
/// <param name="capacity">How many points to make room for: the nodes' count where it is known, so the buffer is
/// allocated once (a mesh has no more points than nodes).</param>
internal sealed class SharedPoints(Transform3D? last, int capacity = 16)
{
    private readonly Dictionary<Shape, int> _vertices = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, int[]> _edges = new(ShapeHasher.Instance);
    private double[] _xyz = new double[3 * Math.Max(1, capacity)]; // x, y, z of each point, in the order met
    private readonly Dictionary<Shape, int> _withoutPolygon = new(ShapeHasher.Instance); // faces meeting an edge without one
    private readonly List<Shape> _withoutOrder = []; // those edges, in the order met
    private readonly List<Shape> _apart = []; // edges a face's nodes were kept apart on, in the order met
    private readonly HashSet<Shape> _apartSet = new(ShapeHasher.Instance);
    private bool[] _shared = new bool[Math.Max(1, capacity)];

    /// <summary>The number of points.</summary>
    public int Count { get; private set; }

    /// <summary>A point: placed, and moved by the last placement.</summary>
    public Point3D this[int point] => new(_xyz[3 * point], _xyz[3 * point + 1], _xyz[3 * point + 2]);

    /// <summary>The points' x, y and z, each in turn: the buffer itself, the first <see cref="Count"/> of them used.</summary>
    public double[] Buffer => _xyz;

    /// <summary>Whether a point is a vertex's or an edge's, which other faces may share; else one face's own node.</summary>
    public bool IsShared(int point) => _shared[point];

    /// <summary>
    /// The point of each node of the face's triangulation, from 1 (entry 0 is unused): the shared point of a vertex or of
    /// an edge's inner node, met before or new; a point of its own for each other node.
    /// </summary>
    public int[] Of(in Face face, Triangulation tri, in Placement loc)
    {
        int[] ids = new int[tri.NodeCount + 1];
        Of(face, tri, loc, ids);
        return ids;
    }

    /// <summary>
    /// <see cref="Of(in Face, Triangulation, in Placement)"/> written into <paramref name="ids"/>, of one more entry than
    /// the triangulation has nodes (entry 0 is unused): a slice of the caller's buffer, so nothing is allocated for it.
    /// </summary>
    public void Of(in Face face, Triangulation tri, in Placement loc, Span<int> ids)
    {
        int nbNodes = tri.NodeCount;
        ids.Fill(-1);
        var pending = new List<(int Node, Shape Key, int Index)>();
        for (var exp = new Explorer(face, ShapeType.Edge); exp.More(); exp.Next())
        {
            Edge edge = ShapeCasts.Edge(exp.Current());
            PolygonOnTriangulation? polygon = Tool.PolygonOnTriangulation(edge, tri, loc);
            if (polygon is null || polygon.NodeCount < 2)
            {
                // no polygon: the edge's nodes stay the face's own, which leaves the mesh open there if another face meets
                // it (Unshared says so)
                int seen = _withoutPolygon.GetValueOrDefault(edge);
                if (seen == 0)
                {
                    _withoutOrder.Add(edge);
                }
                _withoutPolygon[edge] = seen + 1;
                continue;
            }

            int n = polygon.NodeCount;
            bool isDegenerated = Tool.Degenerated(edge);
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            if (!_edges.TryGetValue(edge, out int[]? inner))
            {
                inner = new int[n];
                Array.Fill(inner, -1);
                _edges.Add(edge, inner);
            }

            bool sameCount = inner.Length == n;
            if (!sameCount && !isDegenerated && _apartSet.Add(edge))
            {
                _apart.Add(edge); // another discretisation than the first face's: its inner nodes are kept apart, open
            }
            for (int k = 1; k <= n; k++)
            {
                int node = polygon.Node(k);
                if (node < 1 || node > nbNodes || ids[node] != -1)
                {
                    continue;
                }

                Shape vertex = isDegenerated ? v1 : k == 1 ? v1 : k == n ? v2 : default;
                if (!vertex.IsNull)
                {
                    pending.Add((node, vertex, -1));
                }
                else if (sameCount && !isDegenerated)
                {
                    pending.Add((node, edge, k - 1));
                }
                else
                {
                    continue;
                }

                ids[node] = -2;
            }
        }

        foreach ((int node, Shape key, int index) in pending)
        {
            int id;
            if (index < 0)
            {
                if (!_vertices.TryGetValue(key, out id))
                {
                    id = New(tri, loc, node, shared: true);
                    _vertices.Add(key, id);
                }
            }
            else
            {
                int[] inner = _edges[key];
                id = inner[index];
                if (id < 0)
                {
                    id = inner[index] = New(tri, loc, node, shared: true);
                }
            }

            ids[node] = id;
        }

        for (int node = 1; node <= nbNodes; node++)
        {
            if (ids[node] < 0)
            {
                ids[node] = New(tri, loc, node, shared: false);
            }
        }
    }

    /// <summary>
    /// The edges whose points couldn't be shared between the faces meeting them, so the mesh may be open along them
    /// (decision 2704, made loud on review): an edge without a polygon on a face while another face meets it, and an edge
    /// whose polygon has another number of nodes on a later face than on the first. In the order met; empty for a mesh the
    /// mesher made whole, where neither has been seen.
    /// </summary>
    public List<Shape> Unshared()
    {
        var unshared = new List<Shape>(_apart);
        foreach (Shape edge in _withoutOrder)
        {
            if ((_withoutPolygon[edge] > 1 || _edges.ContainsKey(edge)) && !_apartSet.Contains(edge))
            {
                unshared.Add(edge);
            }
        }

        return unshared;
    }

    /// <summary>
    /// <see cref="Unshared"/> of a meshed shape's faces, as the writers' <c>ProductMesh</c> will share them: for a writer
    /// given a shape, which meshes it and so warns as <c>Mesher.Mesh</c> does.
    /// </summary>
    public static List<Shape> UnsharedOf(in Shape meshed)
    {
        var sharing = new SharedPoints(null);
        int[] ids = [];
        for (var exp = new Explorer(meshed, ShapeType.Face); exp.More(); exp.Next())
        {
            Face face = ShapeCasts.Face(exp.Current());
            if (Tool.Triangulation(face, out Placement loc) is { NodeCount: > 0 } tri)
            {
                if (ids.Length < tri.NodeCount + 1)
                {
                    ids = new int[tri.NodeCount + 1];
                }

                sharing.Of(face, tri, loc, ids.AsSpan(0, tri.NodeCount + 1));
            }
        }

        return sharing.Unshared();
    }

    private int New(Triangulation tri, in Placement loc, int node, bool shared)
    {
        Point3D p = tri.Node(node);
        if (!loc.IsIdentity)
        {
            p = p.Transformed(loc.Transformation);
        }

        if (last is { } move)
        {
            p = p.Transformed(move);
        }

        if (Count == _shared.Length)
        {
            Array.Resize(ref _xyz, 6 * Count);
            Array.Resize(ref _shared, 2 * Count);
        }

        (_xyz[3 * Count], _xyz[3 * Count + 1], _xyz[3 * Count + 2]) = (p.X, p.Y, p.Z);
        _shared[Count] = shared;
        return Count++;
    }
}
