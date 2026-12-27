// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Meshing;

/// <summary>How a shape is meshed (OCCT's <c>IMeshTools_Parameters</c>; docs/api/meshing.md).</summary>
public sealed record MeshOptions
{
    /// <summary>OCCT's defaults, but in parallel.</summary>
    public static MeshOptions Default { get; } = new();

    /// <summary>The largest distance between the mesh and the surface, in model units (or relative to each edge's
    /// size with <see cref="IsRelative"/>); null (the default) for the caller's default: the kernel's 0.001, or the
    /// modeling layer's, in proportion to the shape.</summary>
    public double? LinearDeflection
    {
        get;
        init => field = value is null or > 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The deflection must be more than zero.");
    }

    /// <summary>The largest angle between neighbouring facets; null (the default) for the caller's default: the kernel's
    /// 0.5 radians (about 28.6°), or the modeling layer's 0.2 radians (about 11.5°).</summary>
    public Angle? AngularDeflection
    {
        get;
        init => field = value is null || value.Value.Radians > 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The angle must be more than zero.");
    }

    /// <summary>The distance the kernel meshes to: <see cref="LinearDeflection"/>, or its default, 0.001.</summary>
    internal double Linear => LinearDeflection ?? 1e-3;

    /// <summary>The angle the kernel meshes to: <see cref="AngularDeflection"/>, or its default, 0.5.</summary>
    internal double Angular => AngularDeflection?.Radians ?? 0.5;

    /// <summary>Whether <see cref="LinearDeflection"/> is relative to each edge's size; the faces then take their edges'
    /// largest.</summary>
    public bool IsRelative { get; init; }

    /// <summary>Mesh the edges, then the faces, in parallel: the result is the serial one, bit for bit.</summary>
    public bool Parallel { get; init; } = true;

    /// <summary>
    /// The most triangles the mesh may have, or the operation fails with <see cref="MeshDiagnostics.TooLarge"/>. The default, 10
    /// million, is about 10 GB while meshing, and a part meshed for any real use is a fraction of it (decision 1856).
    /// </summary>
    public long MaxTriangles
    {
        get;
        init => field = value > 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The limit must be more than zero.");
    } = 10_000_000;

    /// <summary>The smallest size of a mesh element; zero (the default) for a tenth of the deflection.</summary>
    public double MinSize
    {
        get;
        init => field = value >= 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The size must be zero or more.");
    }

    /// <summary>Whether a face's internal vertices become nodes of its mesh.</summary>
    public bool IncludeInternalVertices { get; init; } = true;

    /// <summary>
    /// The linear deflection for edges the mesher leaves without a polygon (edges of no face: wires, a compound's free
    /// edges), which <see cref="ShapeMesh"/> discretises itself; null for <see cref="LinearDeflection"/>.
    /// </summary>
    public double? EdgeDeflection
    {
        get;
        init => field = value is null or > 0 ? value : throw new KernelArgumentOutOfRangeException(nameof(value), value, "The deflection must be more than zero.");
    }

    /// <summary>
    /// Whether a face with loose edges, which the mesher makes only to twice their tolerance, is made again to the deflection
    /// asked where its mesh strays from that (decision 84401). Off until the owner rules on its cost: such a hollowed loft
    /// takes 2.4 to 6.5 times as long, about what its walls take where their edges are sound. The warning
    /// <see cref="MeshDiagnostics.DeflectionExceeded"/> is given either way where the mesh strays.
    /// </summary>
    internal bool LooseFacesToAsked { get; init; }

    /// <summary>The engine's parameters: OCCT's defaults for what the options leave alone.</summary>
    internal Engine.Meshing.Tools.ToolParameters ToEngine()
    {
        var parameters = new Engine.Meshing.Tools.ToolParameters
        {
            Deflection = Linear,
            Angle = Angular,
            Relative = IsRelative,
            InParallel = Parallel,
            InternalVerticesMode = IncludeInternalVertices,
            LooseToAsked = LooseFacesToAsked,
            Budget = new Engine.Meshing.Tools.MeshBudget(MaxTriangles),
        };
        if (MinSize > 0)
        {
            parameters.MinSize = MinSize;
        }

        return parameters;
    }
}

/// <summary>
/// A shape's mesh in a few flat buffers, for viewers, renderers and the mesh writers: every face's nodes, unit normals
/// and triangles end to end, every edge's polyline, and the points the nodes are, each once. Coordinates are global (the
/// sub-shapes' placements applied).
/// </summary>
/// <remarks>
/// <para>
/// Meshing doesn't change the shape: <see cref="Mesher.Mesh"/> meshes in a working overlay,
/// reads the meshes out and drops it, so the faces hold no triangles. The same shape and options always give the same
/// mesh.
/// </para>
/// <para>
/// The triangles are index triples into their own face's nodes, wound counter-clockwise seen from outside (a reversed
/// face's flipped): add the face's <see cref="FaceMesh.FirstNode"/> to index <see cref="NodePositions"/>. The buffers are
/// shared, read-only slices of a few arrays; the mesh never changes.
/// </para>
/// <para>
/// <b>Points shared by topology</b> (decision 2704): the faces either side of an edge, and every face at a vertex, share
/// its points. Each node is one of <see cref="PointPositions"/> (<see cref="NodePointIndices"/>), and nodes of one point hold the same
/// numbers in <see cref="NodePositions"/> and <see cref="FaceMesh.ToNodeArray"/>, so the mesh of a closed solid is closed
/// whether it is read by the points' indices (<see cref="ToPointTriangleArray"/>) or by their values (an STL, a viewer
/// joining equal points). Nothing is joined by distance.
/// </para>
/// <para>
/// <b>Placed last</b> (decision 2704): a shape whose own placement is rigid (turns, moves and mirrors, no scale) is
/// meshed as drawn, without it, and each point is then placed by it once, in double precision. So a shape moved or
/// turned by any steps meshes as its as-drawn mesh, moved: the same triangles. A placement that scales is meshed placed,
/// as the deflection is a distance in the placed shape's units.
/// </para>
/// </remarks>
public sealed class ShapeMesh
{
    private readonly FaceMesh[] _faces;
    private readonly EdgePolyline[] _edges;
    private readonly double[] _points; // the points in double precision, x, y, z each
    private float[]? _single; // the points in single precision, made when first asked for (a viewer needs only Positions)

    private static float[] Single(double[] points, int count)
    {
        var single = new float[3 * count];
        for (int i = 0; i < single.Length; i++)
        {
            single[i] = (float)points[i];
        }

        return single;
    }

    internal ShapeMesh(Shape shape, MeshOptions options, MeshBuffers buffers, IReadOnlyList<Shape> faces, IReadOnlyList<Shape> edges,
                       Engine.Meshing.Triangulation?[] triangulations, Placement[] placements)
    {
        Shape = shape;
        Options = options;
        NodePositions = buffers.Positions;
        Normals = buffers.Normals;
        Triangles = buffers.Triangles;
        EdgePositions = buffers.Points;
        NodePointIndices = buffers.NodePoints;
        _points = buffers.SharedPoints;
        PointCount = buffers.PointCount;
        _faces = new FaceMesh[faces.Count];
        for (int i = 0; i < _faces.Length; i++)
        {
            int node = (int)buffers.FaceNodes[i], nodes = (int)buffers.FaceNodes[i + 1] - node;
            int index = (int)buffers.FaceTriangles[i], indices = (int)buffers.FaceTriangles[i + 1] - index;
            _faces[i] = new FaceMesh(faces[i].As<Face>(), this, node, nodes, index, indices, (SurfaceKind)buffers.FaceTypes[i],
                                     triangulations[i], placements[i], faces[i].Orientation);
        }

        _edges = new EdgePolyline[edges.Count];
        for (int i = 0; i < _edges.Length; i++)
        {
            int point = (int)buffers.EdgePoints[i], points = (int)buffers.EdgePoints[i + 1] - point;
            _edges[i] = new EdgePolyline(edges[i].As<Edge>(), EdgePositions.Slice(3 * point, 3 * points), (CurveKind)buffers.EdgeTypes[i]);
        }

        NodeCount = NodePositions.Length / 3;
        TriangleCount = Triangles.Length / 3;
    }

    /// <summary>The shape meshed.</summary>
    public Shape Shape { get; }

    /// <summary>The options it was meshed with.</summary>
    public MeshOptions Options { get; }

    /// <summary>Every face's nodes, x, y, z each.</summary>
    /// <remarks>Global coordinates in single precision, about seven digits: a kilometre (1e6 mm) from the origin they are
    /// rounded by up to 0.03 mm. For a viewer of a part far from the origin, mesh it without its placement
    /// (<c>shape.Located(new Placement())</c>) and draw the mesh at it; <see cref="PointPositions"/> are in double precision.</remarks>
    public ReadOnlyMemory<float> NodePositions { get; }

    /// <summary>The unit normal at each node, x, y, z each, facing out of the face as oriented in the shape.</summary>
    public ReadOnlyMemory<float> Normals { get; }

    /// <summary>Every face's triangles, three indices each into the face's own nodes (from 0).</summary>
    public ReadOnlyMemory<int> Triangles { get; }

    /// <summary>Every edge's polyline, x, y, z per point.</summary>
    public ReadOnlyMemory<float> EdgePositions { get; }

    /// <summary>
    /// The points the faces' nodes are, each once, x, y, z each (decision 2704): a vertex of the shape is one point, and
    /// so is each node along an edge, whichever faces meet there; the other nodes are each a point of their own.
    /// </summary>
    public ReadOnlyMemory<float> PointPositions => LazyInitializer.EnsureInitialized(ref _single, () => Single(_points, PointCount));

    /// <summary>The point of each node of <see cref="NodePositions"/>, an index into <see cref="PointPositions"/>.</summary>
    public ReadOnlyMemory<int> NodePointIndices { get; }

    /// <summary>The number of points.</summary>
    public int PointCount { get; }

    /// <summary>One per distinct face, in the shape's order of exploration (a face met again keeps its first place, with
    /// the orientation of its last occurrence).</summary>
    public IReadOnlyList<FaceMesh> Faces => _faces;

    /// <summary>One per distinct edge, in the same order as the faces.</summary>
    public IReadOnlyList<EdgePolyline> Edges => _edges;

    /// <summary>The number of nodes of all the faces.</summary>
    public int NodeCount { get; }

    /// <summary>The number of triangles of all the faces.</summary>
    public int TriangleCount { get; }

    /// <summary>
    /// Every face's triangles, each indexing the whole <see cref="NodePositions"/> buffer (its face's
    /// <see cref="FaceMesh.FirstNode"/> added): for a renderer that draws the mesh in one call. Made on each call.
    /// </summary>
    public MeshTriangle[] ToTriangleArray()
    {
        var triangles = new MeshTriangle[TriangleCount];
        foreach (FaceMesh face in _faces)
        {
            face.CopyTriangles(triangles.AsSpan(face.FirstTriangle, face.TriangleCount), face.FirstNode);
        }

        return triangles;
    }

    /// <summary>
    /// The points in double precision (<see cref="PointPositions"/> before rounding to single precision), as each node's
    /// <see cref="FaceMesh.ToNodeArray"/> gives it. Made on each call.
    /// </summary>
    public Point3D[] ToPointArray()
    {
        var points = new Point3D[PointCount];
        for (int i = 0; i < points.Length; i++)
        {
            points[i] = new Point3D(_points[3 * i], _points[3 * i + 1], _points[3 * i + 2]);
        }

        return points;
    }

    /// <summary>
    /// Every face's triangles on the shared <see cref="PointPositions"/>, in the faces' order, wound counter-clockwise seen from
    /// outside; a triangle with two corners at one point (at a cone's apex or a sphere's pole, where a degenerate edge's
    /// nodes are one point) is left out, as it has no area. The mesh of a closed solid on these is closed: every edge
    /// between two triangles running opposite ways along it. Made on each call.
    /// </summary>
    public MeshTriangle[] ToPointTriangleArray()
    {
        ReadOnlySpan<int> nodePoints = NodePointIndices.Span;
        var triangles = new List<MeshTriangle>(TriangleCount);
        foreach (FaceMesh face in _faces)
        {
            ReadOnlySpan<int> indices = face.Triangles.Span;
            for (int i = 0; i + 2 < indices.Length; i += 3)
            {
                int a = nodePoints[face.FirstNode + indices[i]], b = nodePoints[face.FirstNode + indices[i + 1]],
                    c = nodePoints[face.FirstNode + indices[i + 2]];
                if (a != b && b != c && a != c)
                {
                    triangles.Add(new MeshTriangle(a, b, c));
                }
            }
        }

        return [.. triangles];
    }

    /// <summary>The edges whose points couldn't be shared between their faces (<see cref="MeshDiagnostics.PointsUnshared"/>).</summary>
    internal IReadOnlyList<Shape> UnsharedEdges { get; init; } = [];

    /// <summary>
    /// Kerf (decision 2796): how many faces' bounds on their distance from the surface weren't proven (sampled from
    /// the surface's curvature, or not measured): a reader that relies on the deflection, as the classifier's winding
    /// number does, reads a mesh only where this is 0.
    /// </summary>
    internal int UnprovenFaces { get; set; }

    /// <summary>
    /// Kerf (decision 2798): the deflection every face's mesh is within, by the mesher's measure: the one asked, or the bound
    /// on the face furthest past it (decision 84401); infinite where a face's mesh wasn't measured.
    /// </summary>
    internal double KeptDeflection { get; set; }

    /// <summary>The box of the faces' points, in double precision (empty for a mesh with no faces' points).</summary>
    internal BoundingBox PointBox()
    {
        if (PointCount == 0)
        {
            return BoundingBox.Empty;
        }

        double x1 = double.PositiveInfinity, y1 = double.PositiveInfinity, z1 = double.PositiveInfinity;
        double x2 = double.NegativeInfinity, y2 = double.NegativeInfinity, z2 = double.NegativeInfinity;
        for (int i = 0; i < PointCount; i++)
        {
            double x = _points[3 * i], y = _points[3 * i + 1], z = _points[3 * i + 2];
            (x1, x2) = (Math.Min(x1, x), Math.Max(x2, x));
            (y1, y2) = (Math.Min(y1, y), Math.Max(y2, y));
            (z1, z2) = (Math.Min(z1, z), Math.Max(z2, z));
        }

        return new BoundingBox(new Point3D(x1, y1, z1), new Point3D(x2, y2, z2));
    }

    /// <summary>The double-precision point of node <paramref name="node"/>.</summary>
    internal Point3D NodePoint(int node)
    {
        int point = NodePointIndices.Span[node];
        return new Point3D(_points[3 * point], _points[3 * point + 1], _points[3 * point + 2]);
    }

    /// <summary>
    /// The mesh as triangles on its points (decision 2812): <see cref="ToPointArray"/> in double precision and
    /// <see cref="ToPointTriangleArray"/> on them, in the faces' order, wound counter-clockwise seen from outside, those with
    /// two corners at one point left out. What every mesh writer writes of it: closed by its points' indices and by their
    /// values where the shape is closed. Null for a mesh with no triangles (a wire's, or a shape none of whose faces could
    /// be meshed). Made on each call.
    /// </summary>
    public TriangleMesh? ToTriangleMesh()
    {
        MeshTriangle[] triangles = ToPointTriangleArray();
        if (triangles.Length == 0)
        {
            return null;
        }

        var corners = new int[3 * triangles.Length];
        for (int i = 0; i < triangles.Length; i++)
        {
            (corners[3 * i], corners[3 * i + 1], corners[3 * i + 2]) = (triangles[i].A, triangles[i].B, triangles[i].C);
        }

        return TriangleMesh.Taking(_points.AsSpan(0, 3 * PointCount).ToArray(), corners);
    }
}

/// <summary>A face's part of a <see cref="ShapeMesh"/>: views into its buffers, and the face's exact nodes.</summary>
public readonly struct FaceMesh
{
    private readonly ShapeMesh _mesh;

    internal FaceMesh(Face face, ShapeMesh mesh, int firstNode, int nodeCount, int firstIndex, int indexCount, SurfaceKind kind,
                      Engine.Meshing.Triangulation? triangulation, Placement placement, Orientation orientation)
    {
        EngineOrientation = orientation;
        Face = face;
        _mesh = mesh;
        FirstNode = firstNode;
        NodeCount = nodeCount;
        FirstTriangle = firstIndex / 3;
        TriangleCount = indexCount / 3;
        Kind = kind;
        EngineTriangulation = triangulation;
        EnginePlacement = placement;
    }

    /// <summary>The face.</summary>
    public Face Face { get; }

    /// <summary>The kind of the face's surface.</summary>
    public SurfaceKind Kind { get; }

    /// <summary>The face's first node in <see cref="ShapeMesh.NodePositions"/> (nodes, not floats).</summary>
    public int FirstNode { get; }

    /// <summary>The number of the face's nodes; zero if it couldn't be meshed.</summary>
    public int NodeCount { get; }

    /// <summary>The face's first triangle in <see cref="ShapeMesh.Triangles"/> (triangles, not indices).</summary>
    public int FirstTriangle { get; }

    /// <summary>The number of the face's triangles.</summary>
    public int TriangleCount { get; }

    /// <summary>The face's nodes, x, y, z each.</summary>
    public ReadOnlyMemory<float> NodePositions => _mesh is null ? default : _mesh.NodePositions.Slice(3 * FirstNode, 3 * NodeCount);

    /// <summary>The unit normals at the face's nodes, x, y, z each.</summary>
    public ReadOnlyMemory<float> Normals => _mesh is null ? default : _mesh.Normals.Slice(3 * FirstNode, 3 * NodeCount);

    /// <summary>The face's triangles: three indices each into its own nodes, from 0.</summary>
    public ReadOnlyMemory<int> Triangles => _mesh is null ? default : _mesh.Triangles.Slice(3 * FirstTriangle, 3 * TriangleCount);

    /// <summary>The face's triangles, indexing its own nodes (from 0), as <see cref="Triangles"/> holds them. Made on
    /// each call.</summary>
    public MeshTriangle[] ToTriangleArray()
    {
        var triangles = new MeshTriangle[TriangleCount];
        CopyTriangles(triangles, 0);
        return triangles;
    }

    internal void CopyTriangles(Span<MeshTriangle> triangles, int offset)
    {
        ReadOnlySpan<int> indices = Triangles.Span;
        for (int i = 0; i < triangles.Length; i++)
        {
            triangles[i] = new MeshTriangle(indices[3 * i] + offset, indices[3 * i + 1] + offset, indices[3 * i + 2] + offset);
        }
    }

    /// <summary>The largest distance between the face's mesh and its surface, as the mesher estimated it.</summary>
    public double Deflection => EngineTriangulation?.Deflection() ?? 0;

    /// <summary>
    /// The face's nodes in double precision, placed: each its point (<see cref="ShapeMesh.ToPointArray"/>), so a node of an
    /// edge or vertex holds the same numbers in every face meeting it (computed on each call).
    /// </summary>
    public Point3D[] ToNodeArray()
    {
        if (_mesh is null || NodeCount == 0)
        {
            return [];
        }

        var nodes = new Point3D[NodeCount];
        for (int i = 0; i < nodes.Length; i++)
        {
            nodes[i] = _mesh.NodePoint(FirstNode + i);
        }

        return nodes;
    }

    /// <summary>The nodes' parameters on the face's surface, or none for a face without them.</summary>
    public Point2D[] ToSurfaceParameterArray()
    {
        if (EngineTriangulation is not { HasUVNodes: true } triangulation)
        {
            return [];
        }

        var nodes = new Point2D[triangulation.NodeCount];
        for (int i = 0; i < nodes.Length; i++)
        {
            nodes[i] = triangulation.UVNode(i + 1);
        }

        return nodes;
    }

    internal Engine.Meshing.Triangulation? EngineTriangulation { get; }

    internal Placement EnginePlacement { get; }

    internal Orientation EngineOrientation { get; }
}

/// <summary>An edge's polyline in a <see cref="ShapeMesh"/>, running the way the edge does. Where the edge bounds a
/// face it is the face mesh's own boundary, so it lies exactly on the shaded surface.</summary>
public readonly struct EdgePolyline
{
    internal EdgePolyline(Edge edge, ReadOnlyMemory<float> points, CurveKind kind)
    {
        Edge = edge;
        Positions = points;
        Kind = kind;
    }

    /// <summary>The edge.</summary>
    public Edge Edge { get; }

    /// <summary>The kind of the edge's curve.</summary>
    public CurveKind Kind { get; }

    /// <summary>The points, x, y, z each.</summary>
    public ReadOnlyMemory<float> Positions { get; }

    /// <summary>The number of points.</summary>
    public int PointCount => Positions.Length / 3;
}

/// <summary>A triangle of a <see cref="ShapeMesh"/>: three node indices from 0, wound counter-clockwise seen from outside
/// (meshing.md).</summary>
/// <param name="A">The first node.</param>
/// <param name="B">The second node.</param>
/// <param name="C">The third node.</param>
public readonly record struct MeshTriangle(int A, int B, int C);
