// Lane RH1 (0.13.0), from its review: ordinary cuts that a step for each parameter of the walking made wrong, loose or
// refused (kernel decision 3576, withdrawn for them). A prism s wide and L s long whose top is a parabola or a spline,
// less a level cylinder of radius r s crossing it at an angle: the section of the cylinder with the top is a walking
// line against a quadric, and the top is the kind of face decision 2653 shortens the step on. With the step each way the
// review found, at s = 100 and L = 5 (a part 100 by 500), the worst edge tolerance at 4.7 for 9.1e-5; at L = 200 and at
// L = 20 across 20 degrees, 0.48 and 0.71 with no diagnostic; L = 10 refused; and at s = 1e-3 a spline top cut 30% short
// in silence. The walking is now as it was before the lane, to the bit, and these hold what it gives.
//
// The volume taken is held against a closed form by quadrature: at each x across the prism the plane x = const cuts the
// cylinder in an ellipse of half height r and half width r / sin(angle), and the part of it under the top is taken.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class PrismCylinderCutTests
{
    // The tops at width 1: a parabola as a Bezier curve, y = 0.8 x (1 − x); a spline through seven points
    private static readonly (double X, double Y)[] Parabola = [(0, 0), (0.5, 0.4), (1, 0)];
    private static readonly (double X, double Y)[] Wave = [(0, 0), (0.15, 0.12), (0.3, -0.05), (0.45, 0.14), (0.6, -0.04), (0.8, 0.1), (1, 0)];

    private static (Part Bar, Func<double, double> Top) Prism(bool wave, double s, double length)
    {
        Point3D[] q = [.. (wave ? Wave : Parabola).Select(p => new Point3D(p.X * s, p.Y * s, 0))];
        IShape top = wave ? new Spline(q) : new Bezier(q);
        var rest = new Polyline([new Point3D(s, 0, 0), new Point3D(s, -s, 0), new Point3D(0, -s, 0), new Point3D(0, 0, 0)]);
        Part bar = Extrude(FillOutline(new IShape[] { top, rest }).Value, length * s).Value;
        if (!wave)
        {
            return (bar, x => 0.8 * x * (1 - x));
        }
        // The spline's height by x, from a dense table of its own edge (20,000 chords: the table's error is far under the
        // tolerance the volumes are held to)
        Edge edge = bar.Edges().First(e => Math.Abs(e.PositionAt(0.3).Z) < 1e-9 * s && Math.Abs(e.PositionAt(0.3).Y + s) > 0.5 * s
                                           && Math.Abs(e.PositionAt(0.3).X) > 1e-9 * s && Math.Abs(e.PositionAt(0.3).X - s) > 1e-9 * s);
        const int n = 20000;
        double[] tx = new double[n + 1], ty = new double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            Point3D p = edge.PositionAt((double)i / n);
            (tx[i], ty[i]) = (p.X / s, p.Y / s);
        }
        if (tx[0] > tx[n])
        {
            Array.Reverse(tx);
            Array.Reverse(ty);
        }
        return (bar, x =>
        {
            int k = Array.BinarySearch(tx, x);
            k = k < 0 ? ~k : k;
            return k <= 0 ? ty[0] : k > n ? ty[n] : ty[k - 1] + (ty[k] - ty[k - 1]) * (x - tx[k - 1]) / (tx[k] - tx[k - 1]);
        });
    }

    // The volume a level cylinder of radius r at height y0, at the angle phi in plan from the prism's length, takes from a
    // prism of width 1 whose top is `top` (the cylinder's ends are outside the prism's sides, its section inside its length)
    private static double Taken(Func<double, double> top, double r, double phi, double y0)
    {
        const int n = 200000;
        double sum = 0, sine = Math.Sin(phi * Math.PI / 180);
        for (int i = 0; i < n; i++)
        {
            // Chebyshev points: the integrand has square-root ends where the top leaves the cylinder
            double t = -Math.PI / 2 + Math.PI * (i + 0.5) / n, x = 0.5 + 0.5 * Math.Sin(t);
            double h = Math.Clamp((top(x) - y0) / r, -1, 1);
            sum += r * r / sine * (h * Math.Sqrt(1 - h * h) + Math.Asin(h) + Math.PI / 2) * 0.5 * Math.Cos(t);
        }
        return sum * Math.PI / n;
    }

    // top, size, length over width, radius over width, angle, height over width; the faces of the cut prism; and the most
    // the worst edge tolerance of the result may be, over the size (the walking as it was gives a third of each or less)
    [Theory]
    [InlineData(false, 100.0, 5.0, 0.05, 30.0, 0.05, 7, 3e-6)]    // 4.7 with the step each way, and warnings
    [InlineData(false, 100.0, 10.0, 0.05, 30.0, 0.05, 7, 3e-6)]   // refused with it
    [InlineData(false, 100.0, 200.0, 0.05, 30.0, 0.05, 7, 3e-6)]  // 0.48 with it, in silence
    [InlineData(false, 100.0, 20.0, 0.05, 20.0, 0.05, 7, 3e-6)]   // 0.71 with it, in silence, and the common part refused
    [InlineData(false, 100.0, 50.0, 0.05, 30.0, 0.05, 7, 3e-6)]
    [InlineData(false, 20.0, 5.0, 0.05, 30.0, 0.05, 7, 3e-6)]     // looser from about this size with it
    [InlineData(false, 50.0, 10.0, 0.05, 30.0, 0.05, 7, 3e-6)]
    [InlineData(false, 1.0, 5.0, 0.05, 30.0, 0.05, 7, 2e-5)]
    [InlineData(false, 1.0, 2000.0, 0.05, 30.0, 0.05, 7, 2e-5)]
    [InlineData(false, 1000.0, 2000.0, 0.05, 30.0, 0.05, 7, 3e-6)] // the common part refused with it
    [InlineData(false, 100.0, 20.0, 0.1, 45.0, 0.13, 7, 3e-6)]
    [InlineData(false, 100.0, 20.0, 0.02, 70.0, 0.05, 7, 3e-6)]
    [InlineData(true, 100.0, 20.0, 0.05, 45.0, 0.05, 9, 3e-5)]
    [InlineData(true, 100.0, 20.0, 0.1, 90.0, 0.05, 8, 3e-5)]
    [InlineData(true, 1e-3, 50.0, 0.2, 90.0, 0.25, 9, 1e-2)]      // 0.004118 taken for 0.005872 with it, valid, in silence
    public void A_level_cylinder_through_a_prism_with_a_curved_top_is_cut_right(bool wave, double s, double length, double r, double phi, double y0,
                                                                                 int faces, double tolerance)
    {
        (Part bar, Func<double, double> top) = Prism(wave, s, length);
        double want = Taken(top, r, phi, y0), cube = s * s * s;
        Part tool = Placement.Translation(new Vector3D(0.5 * s, y0 * s, length * 0.4137 * s))
                    * (Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(phi), Angle.FromDegrees(0)) * (Part)new Cylinder(r * s, 12 * s));

        Result<Part> cut = bar.Subtract(tool), common = bar.Intersect(tool);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.True(cut.Value.IsValid);
        Assert.True(common.Value.IsValid);
        Assert.DoesNotContain(cut.Diagnostics, d => d.Severity == Severity.Warning);
        if (s < 0.01)
        {
            // The section is walked to 5e-6 whatever the size, and here the common part is only 0.001 across: its edges truly lie up to 3.5e-6 off its
            // faces, 0.35% of its size, which it says (kerf.tolerance-grown, kernel decision 88202). The cut part is 0.05 long, and needn't
            var said = Assert.Single(common.Diagnostics, d => d.Severity == Severity.Warning);
            Assert.Equal("kerf.tolerance-grown", said.Code.Value);
            double size = common.Value.Bounds().Value is var box ? box.Minimum.DistanceTo(box.Maximum) : 0;
            Assert.True(common.Value.Verify().Value.Edges.Max(e => e.Distance.Value) > 1e-3 * size, "the edges are nearer than is said");
        }
        else
        {
            Assert.DoesNotContain(common.Diagnostics, d => d.Severity == Severity.Warning);
        }
        Assert.Equal(faces, cut.Value.Faces().Count);

        // The common part is measured by itself; what the cut lost is a difference of two volumes of the whole prism, good
        // to their own measure (1e-7 of the prism here)
        Assert.Equal(want, common.Value.Volume / cube, 1e-5 * want);
        Assert.Equal(want, (bar.Volume - cut.Value.Volume) / cube, 1e-5 * want + 2e-7 * length);

        double worst = ((Shape)cut.Value).AsShape().SubShapes<Kerf.Topology.Edge>().Max(e => Kerf.Engine.Topology.Brep.Tool.Tolerance(e));
        Assert.True(worst <= tolerance * s, $"worst edge tolerance {worst:E2} against {tolerance * s:E2}");
    }
}
