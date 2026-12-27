// Kerf: what writing a mesh's points in single precision loses (not a port of an OCCT file; decision 83017).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Geometry;

namespace Kerf.Exchange;

/// <summary>
/// The warning of a mesh whose points STL, 3MF or glTF hold in single precision, where that moves them by more than the mesh
/// was allowed to be off (decision 83017): a coordinate of 1e6 is rounded to 0.06, so a part of 30 mm a kilometre off comes out
/// with its facets bent. Judged by how far the points written are moved and nothing else: two small parts far apart in one mesh
/// lose as much as one far off, and a sliver of a triangle left flat by a move far below the tolerance loses nothing.
/// </summary>
internal static class SinglePrecision
{
    // A mesh given without the tolerance it was made to is held to this share of its largest piece's size
    private const double ShareOfSize = 1e-4;

    // Past this many times its size from the origin a mesh is far from it, and moving it is the cure; nearer, it is its own
    // extent that single precision can't hold
    private const double Far = 4;

    /// <summary>The warning, or null where rounding moves no point by more than <paramref name="tolerance"/>.</summary>
    /// <param name="p">The points, three numbers each, in the file's own unit and place.</param>
    /// <param name="corners">The triangles, three points each.</param>
    /// <param name="tolerance">The mesh's own tolerance, in the file's unit; null for a mesh given as it is, held to a share of
    /// the size of its largest piece (triangles joined by their points).</param>
    /// <param name="format">The format's name.</param>
    /// <param name="name">The part's name, if it has one.</param>
    public static Diagnostic? Lost(ReadOnlySpan<double> p, ReadOnlySpan<int> corners, double? tolerance, string format, string? name)
    {
        double worst = Moved(p, default, 1);
        if (worst == 0 || worst <= tolerance || tolerance is null && worst <= ShareOfSize * LongestSide(p, corners))
        {
            return null;
        }

        double limit = tolerance ?? ShareOfSize * LargestPiece(p, corners);
        if (worst <= limit)
        {
            return null;
        }

        (double minX, double minY, double minZ) = (double.MaxValue, double.MaxValue, double.MaxValue);
        (double maxX, double maxY, double maxZ) = (double.MinValue, double.MinValue, double.MinValue);
        for (int i = 0; i + 2 < p.Length; i += 3)
        {
            (minX, minY, minZ) = (Math.Min(minX, p[i]), Math.Min(minY, p[i + 1]), Math.Min(minZ, p[i + 2]));
            (maxX, maxY, maxZ) = (Math.Max(maxX, p[i]), Math.Max(maxY, p[i + 1]), Math.Max(maxZ, p[i + 2]));
        }

        double reach = Math.Max(Math.Max(Math.Max(Math.Abs(minX), Math.Abs(maxX)), Math.Max(Math.Abs(minY), Math.Abs(maxY))), Math.Max(Math.Abs(minZ), Math.Abs(maxZ)));
        double size = Math.Sqrt((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY) + (maxZ - minZ) * (maxZ - minZ));
        int flat = Flattened(p, corners);
        string what = name is { Length: > 0 } ? $"In {name}: the" : "The";
        string triangles = flat == 0 ? "" : flat == 1 ? ", and leaves 1 triangle flat or turned over" : string.Create(CultureInfo.InvariantCulture, $", and leaves {flat} triangles flat or turned over");
        string cure = reach > Far * size ? "Write the part near the origin, or as STEP, which keeps every digit."
            : "Write its pieces to files of their own, each near the origin, or write it as STEP, which keeps every digit.";
        return Diagnostic.Warning(ExchangeDiagnostics.PrecisionLost, string.Create(CultureInfo.InvariantCulture,
                $"{what} mesh reaches {reach:G3} from the origin and is {size:G3} across, and {format} holds its points in single precision, which moves them by up to {worst:G3} there (the mesh's own tolerance is {limit:G3}){triangles}. {cure}"))
            .WithValue("distance", reach).WithValue("moved", worst).WithValue(DiagnosticValue.Limit, limit).WithValue("count", flat);
    }

    /// <summary>How far single precision moves the furthest moved of the points, written about <paramref name="about"/> and
    /// times <paramref name="scale"/>, in the points' own unit.</summary>
    public static double Moved(ReadOnlySpan<double> p, Vector3D about, double scale)
    {
        double worst = 0;
        for (int i = 0; i + 2 < p.Length; i += 3)
        {
            double x = (p[i] - about.X) * scale, y = (p[i + 1] - about.Y) * scale, z = (p[i + 2] - about.Z) * scale;
            double dx = (float)x - x, dy = (float)y - y, dz = (float)z - z;
            worst = Math.Max(worst, dx * dx + dy * dy + dz * dz);
        }

        return Math.Sqrt(worst) / scale;
    }

    // The triangles with an area that rounding leaves without one, or turns over
    private static int Flattened(ReadOnlySpan<double> p, ReadOnlySpan<int> corners)
    {
        int flat = 0;
        for (int t = 0; t + 2 < corners.Length; t += 3)
        {
            int a = 3 * corners[t], b = 3 * corners[t + 1], c = 3 * corners[t + 2];
            (double nx, double ny, double nz) = Cross(p[b] - p[a], p[b + 1] - p[a + 1], p[b + 2] - p[a + 2],
                                                      p[c] - p[a], p[c + 1] - p[a + 1], p[c + 2] - p[a + 2]);
            float ax = (float)p[a], ay = (float)p[a + 1], az = (float)p[a + 2];
            (double sx, double sy, double sz) = Cross((double)(float)p[b] - ax, (double)(float)p[b + 1] - ay, (double)(float)p[b + 2] - az,
                                                      (double)(float)p[c] - ax, (double)(float)p[c + 1] - ay, (double)(float)p[c + 2] - az);
            if (nx * nx + ny * ny + nz * nz > 0 && !(nx * sx + ny * sy + nz * sz > 0))
            {
                flat++;
            }
        }

        return flat;
    }

    // The longest side of a triangle: the largest piece is no smaller, and this needs no joining
    private static double LongestSide(ReadOnlySpan<double> p, ReadOnlySpan<int> corners)
    {
        double longest = 0;
        for (int t = 0; t + 2 < corners.Length; t += 3)
        {
            for (int k = 0; k < 3; k++)
            {
                int a = 3 * corners[t + k], b = 3 * corners[t + (k + 1) % 3];
                double x = p[a] - p[b], y = p[a + 1] - p[b + 1], z = p[a + 2] - p[b + 2];
                longest = Math.Max(longest, x * x + y * y + z * z);
            }
        }

        return Math.Sqrt(longest);
    }

    // The size of the largest piece, triangles joined by the points they share: two rods a kilometre apart are 40 mm, not 1 km
    private static double LargestPiece(ReadOnlySpan<double> p, ReadOnlySpan<int> corners)
    {
        int count = p.Length / 3;
        int[] parent = new int[count];
        for (int i = 0; i < count; i++)
        {
            parent[i] = i;
        }

        int Root(int i)
        {
            while (parent[i] != i)
            {
                i = parent[i] = parent[parent[i]];
            }

            return i;
        }

        for (int t = 0; t + 2 < corners.Length; t += 3)
        {
            int root = Root(corners[t]);
            parent[Root(corners[t + 1])] = root;
            parent[Root(corners[t + 2])] = Root(corners[t]);
        }

        var boxes = new Dictionary<int, BoundingBox>();
        for (int i = 0; i < count; i++)
        {
            int root = Root(i);
            boxes[root] = boxes.GetValueOrDefault(root, BoundingBox.Empty).Including(new Point3D(p[3 * i], p[3 * i + 1], p[3 * i + 2]));
        }

        return boxes.Values.Select(static b => b.Size.Magnitude).DefaultIfEmpty(0).Max();
    }

    private static (double X, double Y, double Z) Cross(double ux, double uy, double uz, double vx, double vy, double vz) =>
        (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
}
