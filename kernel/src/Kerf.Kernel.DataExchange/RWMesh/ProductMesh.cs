// New in Kerf (unit 8T): the mesh writers' common part, written fresh over the assembly tree (decision 1232).
// Its rules follow OCCT's RWMesh_FaceIterator (src/DataExchange/TKDE/RWMesh): each face's triangulation in the part's
// coordinates, the winding swapped for a reversed face or a mirroring location, normals reversed for a reversed face.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Library;
using Kerf.Engine.Exchange.Documents;
using Kerf.Engine.Foundation;

using Kerf.Engine.Meshing;

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;

using Kerf.Topology;

namespace Kerf.Engine.Exchange.Mesh;

/// <summary>
/// A part's triangles, in the part's coordinates, gathered from its faces' triangulations into groups of faces sharing
/// a sub-shape colour (faces with none form the group that takes the instance's colour).
/// </summary>
/// <remarks>Faces without a triangulation are skipped (mesh the tree first: <see cref="Tree.Meshed"/>).</remarks>
internal sealed class ProductMesh
{
    /// <summary>A group of faces: the colour of their sub-shapes (null: the instance's), and their triangles.</summary>
    internal sealed class Group
    {
        public ColorWithAlpha? Color;
        public readonly List<double> Positions = []; // x, y, z per node
        public readonly List<float> Normals = [];    // x, y, z per node, if every face has normals
        public readonly List<int> Indices = [];      // three per triangle, from 0
        public readonly List<int> NodeIds = [];      // per node, if shared: the part's mesh point (SharedPoints), -1 for one face's
        public bool HasNormals = true;
        public bool Open;                            // its faces enclose nothing: drawn from both sides

        // Sharing: the group's node of each part node (and normal, a crease giving a node a normal per face)
        public Dictionary<(int Id, float X, float Y, float Z), int>? ByNode;

        public int NbNodes => Positions.Count / 3;

        public int NbTriangles => Indices.Count / 3;
    }

    private ProductMesh(List<Group> groups) => Groups = groups;

    /// <summary>The groups, in the order their first faces come; empty groups left out.</summary>
    public List<Group> Groups { get; }

    /// <summary>The number of triangles.</summary>
    public int NbTriangles => Groups.Sum(g => g.NbTriangles);

    /// <summary>
    /// The part's mesh: its faces (in TopExp_Explorer's order), each with its triangulation placed by the face's
    /// location; with normals (the triangulation's, else computed from the surface if <paramref name="toComputeNormals"/>).
    /// Faces of hidden sub-shapes are left out. Faces of a colour make one group, unless
    /// <paramref name="toMergeFaces"/> is false: then each face is a group of its own (unit 8G1, OCCT's glTF writer
    /// without <c>-mergeFaces</c>).
    /// </summary>
    /// <remarks>
    /// With <paramref name="toShareNodes"/>, faces meeting at an edge share that edge's nodes (Kerf, decisions 2191 and
    /// 2704, <see cref="SharedPoints"/>, as the public mesh shares them): a node of an edge (or a vertex) is one point of
    /// the part, taken from the first face meeting it, and every face's copy of it is that point, not a copy placed by the
    /// face's own location (which can differ in the last digits, so that a slicer, joining only identical vertices, reads
    /// the mesh as open there). Triangles left with two corners the same (zero area, at a degenerate edge) are dropped. A
    /// group holds a point once per normal, and <see cref="Group.NodeIds"/> names the point of each of its nodes, for a
    /// writer sharing nodes across groups.
    /// </remarks>
    /// <param name="part">The part.</param>
    /// <param name="toComputeNormals">Work out normals where a triangulation has none.</param>
    /// <param name="toMergeFaces">One group for all of a colour's faces.</param>
    /// <param name="toShareNodes">Share the nodes of edges.</param>
    /// <param name="open">The faces that enclose nothing (<see cref="OpenFaces"/>), kept in groups of their own; null to
    /// tell none apart.</param>
    /// <param name="pieces">The shapes in the part, where the part places them, whose faces are wanted (<see cref="Pieces"/>);
    /// null for all of its faces.</param>
    public static ProductMesh Make(DocumentProduct part, bool toComputeNormals, bool toMergeFaces = true, bool toShareNodes = false,
                                   HashSet<Shape>? open = null, IReadOnlyList<Shape>? pieces = null)
    {
        SharedPoints? sharing = toShareNodes ? new SharedPoints(null) : null;
        Dictionary<Shape, Style> faceStyles = FaceStyles(part);
        var groups = new List<Group>();
        var byColor = new Dictionary<(ColorWithAlpha?, bool), Group>();

        foreach (Face face in Faces(pieces ?? [part.Shape]))
        {
            ColorWithAlpha? color = null;
            if (faceStyles.TryGetValue(face, out Style style))
            {
                if (!style.IsVisible)
                {
                    continue;
                }
                color = style.SurfaceColor;
            }
            Triangulation? tri = Tool.Triangulation(face, out Placement loc);
            if (tri is null || tri.TriangleCount == 0 || tri.NodeCount == 0)
            {
                continue;
            }

            bool isOpen = open is { Count: > 0 } && open.Contains(face);
            if (!toMergeFaces || !byColor.TryGetValue((color, isOpen), out Group? aGroup))
            {
                aGroup = new Group { Color = color, Open = isOpen };
                groups.Add(aGroup);
                byColor.TryAdd((color, isOpen), aGroup);
            }
            AddFace(aGroup, face, tri, loc, toComputeNormals, sharing);
        }
        foreach (Group aGroup in groups)
        {
            if (!aGroup.HasNormals)
            {
                aGroup.Normals.Clear();
            }
            aGroup.ByNode = null;
        }
        return new ProductMesh(groups);
    }

    private static IEnumerable<Face> Faces(IReadOnlyList<Shape> shapes)
    {
        foreach (Shape shape in shapes)
        {
            for (var exp = new Explorer(shape, ShapeKind.Face); exp.More(); exp.Next())
            {
                yield return ShapeCasts.Face(exp.Current());
            }
        }
    }

    /// <summary>What the part is made of (Kerf, decision 83018): its solids, the shells in none of them, and the faces in
    /// neither, all the last together.</summary>
    public static List<IReadOnlyList<Shape>> Pieces(DocumentProduct part)
    {
        var pieces = new List<IReadOnlyList<Shape>>();
        for (var exp = new Explorer(part.Shape, ShapeKind.Solid); exp.More(); exp.Next())
        {
            pieces.Add([exp.Current()]);
        }

        for (var exp = new Explorer(part.Shape, ShapeKind.Shell, ShapeKind.Solid); exp.More(); exp.Next())
        {
            pieces.Add([exp.Current()]);
        }

        var loose = new List<Shape>();
        for (var exp = new Explorer(part.Shape, ShapeKind.Face, ShapeKind.Shell); exp.More(); exp.Next())
        {
            loose.Add(exp.Current());
        }

        if (loose.Count > 0)
        {
            pieces.Add(loose);
        }

        return pieces;
    }

    // The styles the part's sub-shapes give its faces: the sub-shapes taken from the most general type (compound) to
    // the most specific (face), so that a face's own colour overrides its solid's (decision 1232)
    private static Dictionary<Shape, Style> FaceStyles(DocumentProduct part)
    {
        var result = new Dictionary<Shape, Style>(ShapeHasher.Instance);
        if (part.SubShapes.IsEmpty)
        {
            return result;
        }
        var subs = part.SubShapes
                           .Select((s, i) => (Sub: s, Index: i))
                           .OrderBy(p => (int)p.Sub.Shape.Type)
                           .ThenBy(p => p.Index)
                           .ToList();
        foreach ((SubShape sub, int _) in subs)
        {
            Attributes attributes = sub.Attributes;
            if (!attributes.HasColor && attributes.IsVisible)
            {
                continue;
            }
            for (var exp = new Explorer(sub.Shape, ShapeKind.Face); exp.More(); exp.Next())
            {
                Shape face = exp.Current();
                Style aBase = result.TryGetValue(face, out Style known) ? known : new Style(null, null);
                result[face] = aBase.Merged(attributes);
            }
        }
        return result;
    }

    private static void AddFace(Group theGroup, in Face face, Triangulation tri, in Placement loc, bool toComputeNormals, SharedPoints? sharing)
    {
        Transform3D trsf = loc.Transform;
        bool isIdentity = loc.IsIdentity;
        bool isMirrored = trsf.LinearPart.Determinant < 0.0;
        bool isReversed = face.Orientation == Orientation.Reversed;

        Triangulation? normalsTri = tri.HasNormals
                                            ? tri
                                            : toComputeNormals ? ToolTriangulatedShape.NormalsComputed(face, tri) : null;
        if (normalsTri is null || !normalsTri.HasNormals)
        {
            theGroup.HasNormals = false;
        }

        int aBase = theGroup.NbNodes;
        int nbNodes = tri.NodeCount;
        int[]? shared = sharing?.Of(face, tri, loc);
        int[]? groupNodes = shared is null ? null : new int[nbNodes + 1];
        for (int i = 1; i <= nbNodes; i++)
        {
            Point3D p;
            int id = -1;
            if (shared is not null)
            {
                p = sharing![shared[i]];
                id = sharing.IsShared(shared[i]) ? shared[i] : -1; // -1: a node of this face alone
            }
            else
            {
                p = tri.Node(i);
                if (!isIdentity)
                {
                    p = p.Transformed(trsf);
                }
            }

            float nx = 0, ny = 0, nz = 0;
            if (theGroup.HasNormals)
            {
                Direction3D n = normalsTri!.Normal(i);
                if (isReversed)
                {
                    n = n.Reversed();
                }
                if (!isIdentity)
                {
                    n = n.Transformed(trsf);
                }
                (nx, ny, nz) = ((float)n.X, (float)n.Y, (float)n.Z);
            }

            if (groupNodes is not null)
            {
                if (id >= 0)
                {
                    theGroup.ByNode ??= [];
                    if (theGroup.ByNode.TryGetValue((id, nx, ny, nz), out int known))
                    {
                        groupNodes[i] = known;
                        continue;
                    }
                    theGroup.ByNode.Add((id, nx, ny, nz), theGroup.NbNodes);
                }
                groupNodes[i] = theGroup.NbNodes;
                theGroup.NodeIds.Add(id);
            }
            theGroup.Positions.Add(p.X);
            theGroup.Positions.Add(p.Y);
            theGroup.Positions.Add(p.Z);
            if (theGroup.HasNormals)
            {
                theGroup.Normals.Add(nx);
                theGroup.Normals.Add(ny);
                theGroup.Normals.Add(nz);
            }
        }

        bool toSwap = isReversed ^ isMirrored;
        int nbTris = tri.TriangleCount;
        for (int i = 1; i <= nbTris; i++)
        {
            tri.Triangle(i).Get(out int n1, out int n2, out int n3);
            if (n1 < 1 || n2 < 1 || n3 < 1 || n1 > nbNodes || n2 > nbNodes || n3 > nbNodes)
            {
                continue; // a broken triangle: skipped, as RWMesh's writers would write garbage
            }
            if (toSwap)
            {
                (n2, n3) = (n3, n2);
            }
            if (groupNodes is not null)
            {
                int s1 = shared![n1], s2 = shared[n2], s3 = shared[n3];
                if (s1 == s2 || s1 == s3 || s2 == s3)
                {
                    continue; // two corners one node: a triangle of no area, at a degenerate edge
                }
                theGroup.Indices.Add(groupNodes[n1]);
                theGroup.Indices.Add(groupNodes[n2]);
                theGroup.Indices.Add(groupNodes[n3]);
                continue;
            }
            theGroup.Indices.Add(aBase + n1 - 1);
            theGroup.Indices.Add(aBase + n2 - 1);
            theGroup.Indices.Add(aBase + n3 - 1);
        }
    }
}
