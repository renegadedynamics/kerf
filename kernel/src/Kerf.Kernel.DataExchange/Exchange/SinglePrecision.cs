// Kerf: what writing a mesh's points in single precision loses (not a port of an OCCT file; decision 83017).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;

namespace Kerf.Exchange;

/// <summary>
/// The warning of a mesh too far from the origin for the single precision STL and 3MF hold their points in (decision 83017):
/// a coordinate of 1e6 is rounded to 0.06, so a part of 30 mm a kilometre off comes out with its facets bent and its thin
/// triangles flat. STL has nowhere to keep a placement, so the writer can only say it.
/// </summary>
internal static class SinglePrecision
{
    // A mesh given without the tolerance it was made to is held to this share of its size
    private const double ShareOfSize = 1e-4;

    // A part no further off than this many times its size is as near the origin as makes no odds: moving it gains at most
    // two binary digits, so there is no cure to name, and what rounding does to it was always so
    private const double Near = 4;

    /// <summary>
    /// The warning, or null where the rounding stays within <paramref name="tolerance"/> (that the mesh was made to, null
    /// for a mesh given as it is) and leaves every triangle its area and its side.
    /// </summary>
    /// <param name="p">The points, three numbers each, in the file's own unit and place.</param>
    /// <param name="corners">The triangles, three points each.</param>
    /// <param name="tolerance">The mesh's own tolerance, in the file's unit.</param>
    /// <param name="format">The format's name.</param>
    /// <param name="name">The part's name, if it has one.</param>
    public static Diagnostic? Lost(ReadOnlySpan<double> p, ReadOnlySpan<int> corners, double? tolerance, string format, string? name)
    {
        double worst = 0, reach = 0, minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        for (int i = 0; i + 2 < p.Length; i += 3)
        {
            double x = p[i], y = p[i + 1], z = p[i + 2];
            double dx = (float)x - x, dy = (float)y - y, dz = (float)z - z;
            worst = Math.Max(worst, dx * dx + dy * dy + dz * dz);
            minX = Math.Min(minX, x);
            minY = Math.Min(minY, y);
            minZ = Math.Min(minZ, z);
            maxX = Math.Max(maxX, x);
            maxY = Math.Max(maxY, y);
            maxZ = Math.Max(maxZ, z);
        }

        reach = Math.Max(Math.Max(Math.Max(Math.Abs(minX), Math.Abs(maxX)), Math.Max(Math.Abs(minY), Math.Abs(maxY))), Math.Max(Math.Abs(minZ), Math.Abs(maxZ)));
        double size = Math.Sqrt((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY) + (maxZ - minZ) * (maxZ - minZ));
        if (worst == 0 || !(size > 0) || !(reach > Near * size))
        {
            return null;
        }

        worst = Math.Sqrt(worst);
        double limit = tolerance ?? ShareOfSize * size;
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

        if (worst <= limit && flat == 0)
        {
            return null;
        }

        string what = name is { Length: > 0 } ? $"In {name}: the" : "The";
        string triangles = flat == 0 ? "" : flat == 1 ? ", and leaves 1 triangle flat or turned over" : string.Create(CultureInfo.InvariantCulture, $", and leaves {flat} triangles flat or turned over");
        return Diagnostic.Warning(ExchangeDiagnostics.PrecisionLost, string.Create(CultureInfo.InvariantCulture,
                $"{what} mesh is {reach:G3} from the origin and {size:G3} across, and {format} holds its points in single precision, which moves them by up to {worst:G3} there (the mesh's own tolerance is {limit:G3}){triangles}. Write the part near the origin, or as STEP, which keeps every digit."))
            .WithValue("distance", reach).WithValue("moved", worst).WithValue(DiagnosticValue.Limit, limit).WithValue("count", flat);
    }

    private static (double X, double Y, double Z) Cross(double ux, double uy, double uz, double vx, double vy, double vz) =>
        (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
}
