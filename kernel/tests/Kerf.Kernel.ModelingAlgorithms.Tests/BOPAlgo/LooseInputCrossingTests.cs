// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Fixes;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A solid whose tolerances are a thousandth of its size, met by a small ring (decision 84802). The check of the crossings
/// trusts a grown tolerance only so far, and refused these right results for a piece within it; the points about the crossing
/// show the result is divided, so it is kept. The common alone is refused, checked or not, by its volumes: its faces don't
/// close, 0.40693 about one corner of its box and 0.40918 about the other.
/// </summary>
public class LooseInputCrossingTests
{
    [Fact]
    public void A_right_result_of_loose_inputs_is_not_refused()
    {
        Shape cylinder = Solid.Cylinder(5, 10).Value.Shape;
        double volume = cylinder.IntegrateVolume().Value;
        cylinder = new ShapeToleranceFixer().WithTolerance(cylinder, 1e-3 * Math.Cbrt(volume));
        Shape ring = Solid.Torus(1.287248669321462, 0.9 * 0.28229407730159467, new Frame3D(
            new Point3D(4.109845114481335, -2.843440545906727, 0.0022620487510260725),
            new Direction3D(-0.26111848798650306, -0.9650194876698633, -0.023548325822385897))).Value.Shape;
        var options = new BooleanOptions { CheckResult = false, Simplify = false };
        double inRing = ring.IntegrateVolume().Value;
        double Of(Result<ShapeWithHistory<Shape>> of)
        {
            Assert.True(of.IsSuccess, of.Error?.Message);
            return of.Value.Shape.IntegrateVolume().Value;
        }

        // The volume in both, by points: the ring's own coordinates, turned to the cylinder's
        Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([cylinder], [ring], options);
        Assert.Equal(DiagnosticCode.InvalidResult, common.Error?.Code);
        Assert.Equal(DiagnosticCode.InvalidResult, BooleanOperations.Intersect([cylinder], [ring]).Error?.Code);
        Assert.True(common.TryGetInvalid(out ShapeWithHistory<Shape>? made));
        double overlap = made.Shape.IntegrateVolume().Value;
        Assert.Equal(Counted(), overlap, 0.02 * overlap);
        Assert.Equal(volume - overlap, Of(BooleanOperations.Cut([cylinder], [ring], options)), 0.02 * overlap);
        Assert.Equal(volume + inRing - overlap, Of(BooleanOperations.Fuse([cylinder], [ring], options)), 0.02 * overlap);
        Assert.Equal(volume, Of(BooleanOperations.Split([cylinder], [ring], options)), 0.02 * overlap);
        Assert.Equal(volume + inRing - overlap, Of(BooleanOperations.Partition([cylinder, ring], options)), 0.02 * overlap);
    }

    private static double Counted()
    {
        const double major = 1.287248669321462, minor = 0.9 * 0.28229407730159467;
        var centre = new Point3D(4.109845114481335, -2.843440545906727, 0.0022620487510260725);
        Vector3D axis = new Vector3D(-0.26111848798650306, -0.9650194876698633, -0.023548325822385897).Normalized();
        const int n = 200;
        double half = major + minor, cell = 2 * half / n;
        long both = 0;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                for (int k = 0; k < n; k++)
                {
                    Vector3D off = new((((i + 0.5) / n * 2) - 1) * half, (((j + 0.5) / n * 2) - 1) * half, (((k + 0.5) / n * 2) - 1) * half);
                    Point3D p = centre + off;
                    if (p.Z is <= 0 or >= 10 || (p.X * p.X) + (p.Y * p.Y) >= 25)
                    {
                        continue;
                    }
                    double along = off.Dot(axis), ringward = Math.Sqrt(Math.Max(0, off.Dot(off) - (along * along))) - major;
                    both += (ringward * ringward) + (along * along) < minor * minor ? 1 : 0;
                }
            }
        }
        return both * cell * cell * cell;
    }
}
