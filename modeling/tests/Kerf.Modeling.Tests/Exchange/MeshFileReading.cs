using System.Buffers.Binary;
using System.Globalization;
using System.IO.Compression;
using System.Text;
using System.Text.Json;
using System.Xml.Linq;

namespace Kerf.Modeling.Tests.Exchange;

/// <summary>
/// The tests' own readers of the mesh files Kerf writes (binary and text STL, 3MF, OBJ, binary glTF), each giving the
/// file's points as it stores them (single precision) and its triangles; and a count of open edges, the points joined
/// only where the file holds the same numbers, as a slicer joins them. Written apart from Kerf's readers, so a writer is
/// checked against the format, not against Kerf's reading of it.
/// </summary>
internal static class MeshFileReading
{
    /// <summary>A file's points and triangles (three indices into the points each).</summary>
    internal sealed record Mesh(List<(float X, float Y, float Z)> Points, List<int[]> Triangles)
    {
        /// <summary>The mesh with points of the same numbers made one (-0 and 0 alike), as a slicer joins an STL's.</summary>
        public Mesh Joined()
        {
            var ids = new Dictionary<(float, float, float), int>();
            var points = new List<(float, float, float)>();
            var map = Points.Select(p =>
            {
                var key = (p.X + 0f, p.Y + 0f, p.Z + 0f);
                if (!ids.TryGetValue(key, out int id))
                {
                    id = ids[key] = points.Count;
                    points.Add(key);
                }
                return id;
            }).ToArray();
            return new Mesh(points, [.. Triangles.Select(t => new[] { map[t[0]], map[t[1]], map[t[2]] })]);
        }

        /// <summary>The mesh without its triangles of two corners at one point, which have no area (a sphere's pole).</summary>
        public Mesh WithoutSlivers() => this with { Triangles = [.. Triangles.Where(t => t[0] != t[1] && t[1] != t[2] && t[0] != t[2])] };

        /// <summary>The edges not between exactly two triangles running opposite ways along it, by the points' indices.</summary>
        public int OpenEdges()
        {
            var edges = new Dictionary<(int, int), int>();
            foreach (int[] t in Triangles)
            {
                for (int k = 0; k < 3; k++)
                {
                    var e = (t[k], t[(k + 1) % 3]);
                    edges[e] = edges.GetValueOrDefault(e) + 1;
                }
            }
            return edges.Count(kv => kv.Value != 1 || edges.GetValueOrDefault((kv.Key.Item2, kv.Key.Item1)) != 1);
        }

        /// <summary>The volume enclosed, in double precision.</summary>
        public double Volume() => Triangles.Sum(t =>
        {
            var (a, b, c) = (Points[t[0]], Points[t[1]], Points[t[2]]);
            return ((double)a.X * ((double)b.Y * c.Z - (double)b.Z * c.Y) - (double)a.Y * ((double)b.X * c.Z - (double)b.Z * c.X)
                    + (double)a.Z * ((double)b.X * c.Y - (double)b.Y * c.X)) / 6;
        });

        /// <summary>The triangles as their corners' numbers, for comparing two files' triangles whatever their indexing.</summary>
        public List<((float, float, float), (float, float, float), (float, float, float))> Corners() =>
            [.. Triangles.Select(t => (Key(Points[t[0]]), Key(Points[t[1]]), Key(Points[t[2]])))];

        private static (float, float, float) Key((float X, float Y, float Z) p) => (p.X + 0f, p.Y + 0f, p.Z + 0f);
    }

    /// <summary>A binary STL: three points of its own per triangle.</summary>
    public static Mesh BinaryStl(byte[] data)
    {
        int count = checked((int)BinaryPrimitives.ReadUInt32LittleEndian(data.AsSpan(80)));
        Assert.Equal(84 + 50L * count, data.Length);
        var points = new List<(float, float, float)>(3 * count);
        for (int i = 0; i < count; i++)
        {
            for (int k = 0; k < 3; k++)
            {
                int at = 84 + 50 * i + 12 + 12 * k;
                points.Add((BinaryPrimitives.ReadSingleLittleEndian(data.AsSpan(at)), BinaryPrimitives.ReadSingleLittleEndian(data.AsSpan(at + 4)),
                            BinaryPrimitives.ReadSingleLittleEndian(data.AsSpan(at + 8))));
            }
        }
        return new Mesh(points, [.. Enumerable.Range(0, count).Select(i => new[] { 3 * i, 3 * i + 1, 3 * i + 2 })]);
    }

    /// <summary>A text STL: each <c>vertex</c> line's numbers read as single precision.</summary>
    public static Mesh TextStl(byte[] data)
    {
        var points = new List<(float, float, float)>();
        foreach (string line in Encoding.ASCII.GetString(data).Split('\n'))
        {
            string[] words = line.Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (words.Length == 4 && words[0] == "vertex")
            {
                points.Add((Float(words[1]), Float(words[2]), Float(words[3])));
            }
        }
        Assert.Equal(0, points.Count % 3);
        return new Mesh(points, [.. Enumerable.Range(0, points.Count / 3).Select(i => new[] { 3 * i, 3 * i + 1, 3 * i + 2 })]);
    }

    /// <summary>A 3MF's objects with meshes, each its vertices and triangles, in the order written; and the model.</summary>
    public static (List<Mesh> Objects, XDocument Model) ThreeMf(byte[] data)
    {
        using var zip = new ZipArchive(new MemoryStream(data));
        var model = XDocument.Load(zip.GetEntry("3D/3dmodel.model")!.Open());
        var objects = new List<Mesh>();
        foreach (XElement mesh in model.Descendants().Where(e => e.Name.LocalName == "mesh"))
        {
            var points = mesh.Descendants().Where(e => e.Name.LocalName == "vertex")
                             .Select(v => (Float(v.Attribute("x")!.Value), Float(v.Attribute("y")!.Value), Float(v.Attribute("z")!.Value))).ToList();
            var triangles = mesh.Descendants().Where(e => e.Name.LocalName == "triangle")
                                .Select(t => new[] { int.Parse(t.Attribute("v1")!.Value, CultureInfo.InvariantCulture), int.Parse(t.Attribute("v2")!.Value, CultureInfo.InvariantCulture),
                                                     int.Parse(t.Attribute("v3")!.Value, CultureInfo.InvariantCulture) }).ToList();
            objects.Add(new Mesh(points, triangles));
        }
        return (objects, model);
    }

    /// <summary>An OBJ's <c>v</c> lines and <c>f</c> lines (indices from 1, a face's <c>v/vt/vn</c> taken by its first).</summary>
    public static Mesh Obj(byte[] data)
    {
        var points = new List<(float, float, float)>();
        var triangles = new List<int[]>();
        foreach (string line in Encoding.ASCII.GetString(data).Split('\n'))
        {
            string[] words = line.Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (words.Length == 4 && words[0] == "v")
            {
                points.Add((Float(words[1]), Float(words[2]), Float(words[3])));
            }
            else if (words.Length == 4 && words[0] == "f")
            {
                triangles.Add([.. words.Skip(1).Select(w => int.Parse(w.Split('/')[0], CultureInfo.InvariantCulture) - 1)]);
            }
        }
        return new Mesh(points, triangles);
    }

    /// <summary>A binary glTF's primitives, all in one mesh, each primitive's vertices its own.</summary>
    public static Mesh Glb(byte[] glb)
    {
        int jsonLength = BinaryPrimitives.ReadInt32LittleEndian(glb.AsSpan(12));
        using var json = JsonDocument.Parse(Encoding.UTF8.GetString(glb, 20, jsonLength));
        int binStart = 20 + jsonLength + 8;
        JsonElement root = json.RootElement;
        JsonElement accessors = root.GetProperty("accessors"), views = root.GetProperty("bufferViews");
        int Offset(JsonElement accessor)
        {
            JsonElement view = views[accessor.GetProperty("bufferView").GetInt32()];
            return binStart + (view.TryGetProperty("byteOffset", out JsonElement o) ? o.GetInt32() : 0)
                            + (accessor.TryGetProperty("byteOffset", out JsonElement a) ? a.GetInt32() : 0);
        }
        var points = new List<(float, float, float)>();
        var triangles = new List<int[]>();
        foreach (JsonElement mesh in root.GetProperty("meshes").EnumerateArray())
        {
            foreach (JsonElement primitive in mesh.GetProperty("primitives").EnumerateArray())
            {
                JsonElement position = accessors[primitive.GetProperty("attributes").GetProperty("POSITION").GetInt32()];
                int at = Offset(position), first = points.Count;
                for (int i = 0; i < position.GetProperty("count").GetInt32(); i++)
                {
                    points.Add((BinaryPrimitives.ReadSingleLittleEndian(glb.AsSpan(at + 12 * i)), BinaryPrimitives.ReadSingleLittleEndian(glb.AsSpan(at + 12 * i + 4)),
                                BinaryPrimitives.ReadSingleLittleEndian(glb.AsSpan(at + 12 * i + 8))));
                }
                JsonElement indices = accessors[primitive.GetProperty("indices").GetInt32()];
                int start = Offset(indices);
                bool isShort = indices.GetProperty("componentType").GetInt32() == 5123;
                int Index(int i) => first + (isShort ? BinaryPrimitives.ReadUInt16LittleEndian(glb.AsSpan(start + 2 * i))
                                                     : (int)BinaryPrimitives.ReadUInt32LittleEndian(glb.AsSpan(start + 4 * i)));
                for (int t = 0; t < indices.GetProperty("count").GetInt32() / 3; t++)
                {
                    triangles.Add([Index(3 * t), Index(3 * t + 1), Index(3 * t + 2)]);
                }
            }
        }
        return new Mesh(points, triangles);
    }

    /// <summary>A Kerf mesh's face nodes as they are given (each face's nodes its own), its triangles on them.</summary>
    public static Mesh Nodes(Kerf.Meshing.ShapeMesh mesh)
    {
        ReadOnlySpan<float> p = mesh.NodePositions.Span;
        var points = new List<(float, float, float)>(mesh.NodeCount);
        for (int i = 0; i < mesh.NodeCount; i++)
        {
            points.Add((p[3 * i], p[3 * i + 1], p[3 * i + 2]));
        }
        return new Mesh(points, [.. mesh.ToTriangleArray().Select(t => new[] { t.A, t.B, t.C })]);
    }

    /// <summary>A Kerf triangle mesh's points, in single precision as a file holds them, and its triangles.</summary>
    public static Mesh Nodes(Kerf.Meshing.TriangleMesh mesh)
    {
        ReadOnlySpan<double> p = mesh.PointPositions.Span;
        var points = new List<(float, float, float)>(mesh.PointCount);
        for (int i = 0; i < mesh.PointCount; i++)
        {
            points.Add(((float)p[3 * i], (float)p[3 * i + 1], (float)p[3 * i + 2]));
        }
        ReadOnlySpan<int> c = mesh.Triangles.Span;
        var triangles = new List<int[]>(mesh.TriangleCount);
        for (int t = 0; t < mesh.TriangleCount; t++)
        {
            triangles.Add([c[3 * t], c[3 * t + 1], c[3 * t + 2]]);
        }
        return new Mesh(points, triangles);
    }

    private static float Float(string text) => float.Parse(text, NumberStyles.Float, CultureInfo.InvariantCulture);
}
