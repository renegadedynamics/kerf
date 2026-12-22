// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Measurement;

namespace Kerf.Meshing;

/// <summary>
/// A mesh's area, volume, centre and inertia, exact for its triangles in closed form (decision 2807): each triangle's
/// moments, or each tetrahedron's from a point to it (divergence theorem), summed with compensation about the centre of
/// the triangles' box, so a part far from the origin isn't measured as differences of large numbers. What isn't exact is
/// the arithmetic, and <see cref="MassProperties.EstimatedError"/> bounds the mass's: each term's rounding (at most a few units
/// in the last place of the product of its sides' lengths, a triangle's two sides from one corner for an area, the
/// three corners' distances from the centre for a volume) and the sums'. The centre and inertia are taken from the
/// points moved to the box's centre, each rounded by up to a unit of its distance from it: relative to their own size
/// they are as good as the mass, but Error is the mass's alone. How far the triangles are from the part they were
/// made of isn't in them, so nothing here says it.
/// </summary>
internal static class MeshMeasures
{
    private const double Unit = 1.1102230246251565e-16;

    /// <summary>The measures of <paramref name="dimension"/> (area or volume) of the triangles on the points.</summary>
    public static MassProperties Of(ReadOnlySpan<double> p, ReadOnlySpan<int> tri, Dimension dimension) =>
        MeasureOperations.ToMassProperties(PropertiesOf(p, tri, dimension, out double error), dimension) with { EstimatedError = error };

    /// <summary>The engine's properties of the triangles, for the shapes' measures, and the bound on their rounding.</summary>
    public static Properties PropertiesOf(ReadOnlySpan<double> p, ReadOnlySpan<int> tri, Dimension dimension, out double error)
    {
        // The box's centre, which the moments are taken about
        double[] lo = [double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity];
        double[] hi = [double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity];
        foreach (int c in tri)
        {
            for (int axis = 0; axis < 3; axis++)
            {
                lo[axis] = Math.Min(lo[axis], p[3 * c + axis]);
                hi[axis] = Math.Max(hi[axis], p[3 * c + axis]);
            }
        }

        double ox = 0.5 * (lo[0] + hi[0]), oy = 0.5 * (lo[1] + hi[1]), oz = 0.5 * (lo[2] + hi[2]);
        Span<Sum> s = stackalloc Sum[10];
        error = 0;
        bool volume = dimension == Dimension.Volume;
        for (int t = 0; t < tri.Length / 3; t++)
        {
            int a = 3 * tri[3 * t], b = 3 * tri[3 * t + 1], c = 3 * tri[3 * t + 2];
            double ax = p[a] - ox, ay = p[a + 1] - oy, az = p[a + 2] - oz;
            double bx = p[b] - ox, by = p[b + 1] - oy, bz = p[b + 2] - oz;
            double cx = p[c] - ox, cy = p[c + 1] - oy, cz = p[c + 2] - oz;
            double weight, first, second;
            if (volume)
            {
                // The tetrahedron from the centre: six times its volume is the determinant
                double det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
                weight = det / 6;
                first = det / 24;
                second = det / 120;
                error += 16 * Unit * Length(ax, ay, az) * Length(bx, by, bz) * Length(cx, cy, cz) / 6;
            }
            else
            {
                // From the sides as the points give them, not as moved to the centre: moving rounds each point by up
                // to a unit of its distance from the centre, which a sliver's area can't afford. Each side's
                // difference rounds by a unit of its length, so the area's rounding is bounded by the sides' lengths'
                // product, not by the area (a sliver's is far smaller)
                double ux = p[b] - p[a], uy = p[b + 1] - p[a + 1], uz = p[b + 2] - p[a + 2];
                double vx = p[c] - p[a], vy = p[c + 1] - p[a + 1], vz = p[c + 2] - p[a + 2];
                double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
                double area = 0.5 * Length(nx, ny, nz);
                weight = area;
                first = area / 3;
                second = area / 12;
                error += 16 * Unit * Length(ux, uy, uz) * Length(vx, vy, vz);
            }

            double sx = ax + bx + cx, sy = ay + by + cy, sz = az + bz + cz;
            s[0].Add(weight);
            s[1].Add(first * sx);
            s[2].Add(first * sy);
            s[3].Add(first * sz);
            // ∫ x_i x_j over a simplex with a corner at the centre: its weight's share times the corners' sum of
            // products plus the product of their sums
            s[4].Add(second * (ax * ax + bx * bx + cx * cx + sx * sx));
            s[5].Add(second * (ay * ay + by * by + cy * cy + sy * sy));
            s[6].Add(second * (az * az + bz * bz + cz * cz + sz * sz));
            s[7].Add(second * (ax * ay + bx * by + cx * cy + sx * sy));
            s[8].Add(second * (ay * az + by * bz + cy * cz + sy * sz));
            s[9].Add(second * (az * ax + bz * bx + cz * cx + sz * sx));
        }

        double mass = s[0].Value;
        // The sums' own rounding, compensated, is a couple of units of the largest partial sum: within the bound already
        // for terms of one sign; for terms of both (a volume) the terms' sizes bound it
        error += 4 * Unit * Math.Abs(mass);
        return new MeshProperties(new Point3D(ox, oy, oz), mass,
                                       mass == 0 ? default : new Point3D(s[1].Value / mass, s[2].Value / mass, s[3].Value / mass),
                                       s[4].Value, s[5].Value, s[6].Value, s[7].Value, s[8].Value, s[9].Value);
    }

    private static double Length(double x, double y, double z) => Math.Sqrt(x * x + y * y + z * z);

    /// <summary>A sum compensated as Neumaier's: the bits each addition drops kept and added back at the end.</summary>
    private struct Sum
    {
        private double _sum, _lost;

        public readonly double Value => _sum + _lost;

        public void Add(double x)
        {
            double t = _sum + x;
            _lost += Math.Abs(_sum) >= Math.Abs(x) ? (_sum - t) + x : (x - t) + _sum;
            _sum = t;
        }
    }

    /// <summary>The engine's properties made of moments taken about a point (its inertia as OCCT keeps it there).</summary>
    private sealed class MeshProperties : Properties
    {
        public MeshProperties(Point3D about, double mass, Point3D centre, double xx, double yy, double zz, double xy, double yz, double zx)
            : base(about)
        {
            _dim = mass;
            _g = centre;
            // OCCT's matrix of inertia at its point: the moments about its axes on the diagonal, the products negated off it
            _inertia = new Matrix3x3(yy + zz, -xy, -zx, -xy, xx + zz, -yz, -zx, -yz, xx + yy);
        }
    }
}

public sealed partial class TriangleMesh
{
    /// <summary>The triangles' area, exact for them to the arithmetic's rounding (decision 2807), whatever else is true of the mesh.</summary>
    public double Area => MeshMeasures.Of(_positions, _corners, Dimension.Area).Mass;

    /// <summary>The box round the points the triangles use, exactly: their least and greatest coordinates, nothing added.</summary>
    public BoundingBox Bounds
    {
        get
        {
            double[] lo = [double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity];
            double[] hi = [double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity];
            foreach (int c in _corners)
            {
                for (int axis = 0; axis < 3; axis++)
                {
                    lo[axis] = Math.Min(lo[axis], _positions[3 * c + axis]);
                    hi[axis] = Math.Max(hi[axis], _positions[3 * c + axis]);
                }
            }

            return new BoundingBox(new Point3D(lo[0], lo[1], lo[2]), new Point3D(hi[0], hi[1], hi[2]));
        }
    }

    /// <summary>
    /// The triangles' area, or the volume they enclose, with its centre and inertia, in closed form (decision 2807):
    /// exact for the triangles, its <see cref="MassProperties.EstimatedError"/> a bound on the arithmetic's rounding.
    /// </summary>
    /// <param name="dimension"><see cref="Dimension.Area"/> or <see cref="Dimension.Volume"/>.</param>
    /// <param name="cancellationToken">Stops the checks a volume needs.</param>
    /// <returns>
    /// The area always, of the triangles as they are. A volume only of a mesh that bounds a solid, checked as
    /// <see cref="ToSolid"/> checks it (closed, one fan at each point, no triangle of no area, none crossing another),
    /// with <c>mesh.flipped</c> and <c>mesh.inside-out</c> where triangles were turned round to face out; otherwise the
    /// failure saying why (<c>mesh.open</c> for a mesh with holes: it encloses no volume, and none is made up).
    /// </returns>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="dimension"/> is a length, which a mesh's triangles don't have.</exception>
    public Result<MassProperties> Measure(Dimension dimension, CancellationToken cancellationToken = default)
    {
        switch (dimension)
        {
            case Dimension.Area:
                return MeshMeasures.Of(_positions, _corners, Dimension.Area);
            case Dimension.Volume:
                MeshAnalysis analysis = Analysis(cancellationToken);
                return analysis.IsSound
                    ? Result<MassProperties>.Success(MeshMeasures.Of(analysis.Points, analysis.Triangles, Dimension.Volume), [.. analysis.Warnings])
                    : Result<MassProperties>.Failure([.. analysis.Errors]);
            default:
                throw new KernelArgumentOutOfRangeException(nameof(dimension), dimension, "A mesh has an area and a volume, not a length.");
        }
    }
}
