// The reviewer's repro (kernel decision 2735): a closed wire of a rational B-spline and a line down the axis, revolved a
// whole turn about Z. OCCT's sampled extrema stepped over the basin nearest a point and DistanceTo said 2.1429 to the face
// and to the shape, where the point is 0.00046 from the surface; the kernel now searches such a face to the end.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class DistanceSearchTests
{
    private static readonly Point3D[] Poles = [new(0, 0, 0), new(4, 0, 0.2), new(0.3, 0, 3), new(5, 0, 5), new(0, 0, 6)];

    // Solid.Revolve of a wire, deleted (decision 52003): the face of the wire, as Face.Make made it, revolved
    private static Solid Repro() =>
        (Solid)global::Kerf.Construction.Sweeps.Revolve(
            global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new BSpline(Poles, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], 3, [1, 20, 1, 20, 1]).Edge,
                                                                                    global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 6), new Point3D(0, 0, 0)).Value]).Value, planarOnly: true, fix: true).Value,
            Axis3D.ZAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;

    // The least distance from (rho, z) to the profile in the point's meridian plane: scanned finely, then each sample less
    // than its neighbours refined by golden sections
    private static double Meridian(Point3D p)
    {
        var curve = new BSplineCurve3D(Poles, [0, 0.5, 1], [4, 1, 4], 3, false, [1, 20, 1, 20, 1]);
        double rho = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        double F(double t)
        {
            Point3D q = curve.Evaluate(t);
            return Math.Sqrt((rho - q.X) * (rho - q.X) + (p.Z - q.Z) * (p.Z - q.Z));
        }

        const int n = 100000;
        var values = Enumerable.Range(0, n + 1).Select(i => F((double)i / n)).ToArray();
        double best = values.Min();
        for (int i = 0; i <= n; i++)
        {
            if ((i > 0 && values[i - 1] < values[i]) || (i < n && values[i + 1] < values[i]))
                continue;
            double lo = Math.Max(0, i - 1) / (double)n, hi = Math.Min(n, i + 1) / (double)n, g = (Math.Sqrt(5) - 1) / 2;
            for (int k = 0; k < 80; k++)
            {
                double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
                if (F(x1) < F(x2))
                    hi = x2;
                else
                    lo = x1;
            }

            best = Math.Min(best, F(0.5 * (lo + hi)));
        }

        return best;
    }

    [Fact]
    public void A_point_near_a_rational_revolution_is_as_far_as_its_nearest_basin()
    {
        Solid solid = Repro();
        Face face = solid.Faces().Single(f => f.GeomType == GeometryKind.Revolution);
        var point = new Point3D(-1.45837, -1.53059, 5.5763);
        double expected = Meridian(point);
        Assert.True(expected < 0.001);

        using var warnings = Warnings.Capture();
        double distance = face.DistanceTo(point);
        Assert.True(Math.Abs(distance - expected) < 1e-9, $"{distance} isn't {expected}");
        var (onFace, _) = face.ClosestPoints(point);
        Assert.Equal(distance, onFace.DistanceTo(point), 9);
        Assert.Empty(warnings.Diagnostics);
    }

    [Fact]
    public void A_point_inside_the_revolved_solid_is_no_distance_from_it_and_one_outside_its_nearest_basins_distance()
    {
        Solid solid = Repro();
        // The reviewer's point is inside the solid
        Assert.Equal(0, solid.DistanceTo(new Point3D(-1.45837, -1.53059, 5.5763)));

        // Outside, beside the same basin
        var outside = new Point3D(-1.4, -1.47, 5.6);
        double expected = Meridian(outside);
        double distance = solid.DistanceTo(outside);
        Assert.True(Math.Abs(distance - expected) < 1e-9, $"{distance} isn't {expected}");
    }
}
