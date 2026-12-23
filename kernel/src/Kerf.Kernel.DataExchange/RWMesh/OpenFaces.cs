// New in Kerf (decision 83305), not a port: the faces of a part that enclose nothing, for the mesh writers.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Mesh;

/// <summary>
/// The faces of a part that enclose nothing (decision 83305): a sheet, or a skin with a side missing. Told by the topology,
/// a closed solid's or shell's faces passed over at the cost of a look at its edges; what is left, pieces joined by shared
/// edges with an edge only one face has, is then put to its mesh, as six faces laid edge to edge but never sewn hold a file's
/// triangles closed.
/// </summary>
internal static class OpenFaces
{
    /// <summary>What a writer of a tree asks of its parts: their open faces, and whether they are warned of.</summary>
    internal sealed class Asked(bool warns)
    {
        public bool Warns { get; } = warns;

        /// <summary>The open faces of the parts' products, in the products' coordinates.</summary>
        public HashSet<Shape> Faces { get; } = new(ShapeHasher.Instance);
    }

    /// <summary>The part's open faces as <paramref name="meshed"/>, a meshed shape, has them; none where its mesh is closed.</summary>
    public static List<Face> Of(in Shape meshed)
    {
        List<Face> candidates = Candidates(meshed);
        return candidates.Count == 0 || MeshOpen(candidates) ? candidates : [];
    }

    /// <summary>The faces whose pieces have an edge met once, or no edges at all (a face made of a mesh alone).</summary>
    public static List<Face> Candidates(in Shape shape)
    {
        var closed = new HashSet<Shape>(ShapeHasher.Instance);
        for (var shells = new Explorer(shape, ShapeKind.Shell); shells.More(); shells.Next())
        {
            if (Tool.IsClosed(shells.Current()))
            {
                for (var exp = new Explorer(shells.Current(), ShapeKind.Face); exp.More(); exp.Next())
                {
                    closed.Add(exp.Current());
                }
            }
        }

        var faces = new List<Face>();
        for (var exp = new Explorer(shape, ShapeKind.Face); exp.More(); exp.Next())
        {
            // A face twice in the part counts twice, as its triangles are written twice
            if (!closed.Contains(exp.Current()))
            {
                faces.Add(ShapeCasts.Face(exp.Current()));
            }
        }

        if (faces.Count == 0)
        {
            return faces;
        }

        int[] piece = [.. Enumerable.Range(0, faces.Count)];
        int Root(int i)
        {
            while (piece[i] != i)
            {
                i = piece[i] = piece[piece[i]];
            }
            return i;
        }

        var met = new Dictionary<Shape, (int Face, int Times)>(ShapeHasher.Instance);
        var bound = new bool[faces.Count];
        for (int i = 0; i < faces.Count; i++)
        {
            for (var exp = new Explorer(faces[i], ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (Tool.Degenerated(edge) || edge.Orientation is Orientation.Internal or Orientation.External)
                {
                    continue;
                }

                bound[i] = true;
                if (met.TryGetValue(edge, out var before))
                {
                    piece[Root(i)] = Root(before.Face);
                    met[edge] = (before.Face, before.Times + 1);
                }
                else
                {
                    met.Add(edge, (i, 1));
                }
            }
        }

        var open = new HashSet<int>();
        foreach (var (face, times) in met.Values)
        {
            if (times == 1)
            {
                open.Add(Root(face));
            }
        }

        return [.. faces.Where((_, i) => !bound[i] || open.Contains(Root(i)))];
    }

    /// <summary>Whether triangles leave an edge only one of them has, their corners at one place (in single precision, as the
    /// files hold them) taken as one.</summary>
    public static bool MeshOpen(TriangleMesh mesh)
    {
        ReadOnlySpan<double> p = mesh.PointPositions.Span;
        var welded = new Welded(mesh.TriangleCount);
        var ids = new int[mesh.PointCount];
        for (int i = 0; i < ids.Length; i++)
        {
            ids[i] = welded.Point(p[3 * i], p[3 * i + 1], p[3 * i + 2]);
        }

        ReadOnlySpan<int> t = mesh.Triangles.Span;
        for (int i = 0; i + 2 < t.Length; i += 3)
        {
            welded.Triangle(ids[t[i]], ids[t[i + 1]], ids[t[i + 2]]);
        }

        return welded.IsOpen;
    }

    private static bool MeshOpen(List<Face> faces)
    {
        var sharing = new SharedPoints(null);
        var welded = new Welded(0);
        foreach (Face face in faces)
        {
            Triangulation? tri = Tool.Triangulation(face, out Placement loc);
            if (tri is null)
            {
                continue;
            }

            int[] shared = sharing.Of(face, tri, loc);
            var ids = new int[shared.Length];
            for (int i = 1; i < ids.Length; i++)
            {
                Point3D point = sharing[shared[i]];
                ids[i] = welded.Point(point.X, point.Y, point.Z);
            }

            for (int i = 1; i <= tri.TriangleCount; i++)
            {
                tri.Triangle(i).Get(out int a, out int b, out int c);
                if (Math.Min(a, Math.Min(b, c)) >= 1 && Math.Max(a, Math.Max(b, c)) < ids.Length)
                {
                    welded.Triangle(ids[a], ids[b], ids[c]);
                }
            }
        }

        return welded.IsOpen;
    }

    /// <summary>The warning (<see cref="ExchangeDiagnostics.SurfaceNotClosed"/>) of a part with open faces; null for none.</summary>
    public static Diagnostic? Warning(List<Face> open, string? name) =>
        open.Count == 0 ? null
            : Diagnostic.Warning(ExchangeDiagnostics.SurfaceNotClosed,
                    $"{name ?? "A part"} has {open.Count} {(open.Count == 1 ? "face that encloses" : "faces that enclose")} nothing (an open surface, or a skin with a side missing): written as {(open.Count == 1 ? "it is" : "they are")}, but {(open.Count == 1 ? "it has" : "they have")} no inside to print. Thicken the surface, or close it into a solid.")
                .WithValue("count", open.Count).WithShapes(open.Select(f => (Shape)f));

    // Points merged by their place in single precision, and how many triangles have each edge between two
    private sealed class Welded(int triangles)
    {
        private readonly Dictionary<(float X, float Y, float Z), int> _points = [];
        private readonly Dictionary<(int, int), int> _edges = new(3 * triangles / 2);

        public bool IsOpen => _edges.ContainsValue(1);

        public int Point(double x, double y, double z)
        {
            // + 0f: a negative zero is zero
            var at = ((float)x + 0f, (float)y + 0f, (float)z + 0f);
            if (!_points.TryGetValue(at, out int id))
            {
                _points.Add(at, id = _points.Count);
            }

            return id;
        }

        public void Triangle(int a, int b, int c)
        {
            if (a == b || b == c || a == c)
            {
                return;
            }

            Edge(a, b);
            Edge(b, c);
            Edge(c, a);
        }

        private void Edge(int a, int b)
        {
            var key = a < b ? (a, b) : (b, a);
            _edges[key] = _edges.GetValueOrDefault(key) + 1;
        }
    }
}
