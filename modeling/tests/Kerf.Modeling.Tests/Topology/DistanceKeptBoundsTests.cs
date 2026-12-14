// Decision 90342 (lofthang review 1, N2): a frozen shape's pole bounds are made once and kept with it, so DistanceTo(point)
// on a B-spline of many poles no longer cuts it into its patches at every call (a 1000-pole centerline: 42 ms a call,
// now 2.3 ms). Kept bounds are shared across threads; the answers are those of bounds made afresh, bit for bit.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;

public class DistanceKeptBoundsTests
{
    private static Shape Wave(int count)
    {
        const int degree = 3;
        var poles = Enumerable.Range(0, count).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        int spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var mults = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        return (Shape)ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, mults, degree)).Value;
    }

    [Fact]
    public void Distances_on_one_shape_from_many_threads_are_those_of_a_shape_seen_afresh()
    {
        var rnd = new Random(7);
        var points = Enumerable.Range(0, 96).Select(_ => new Point3D(rnd.NextDouble() * 50, rnd.NextDouble() * 2 - 1, rnd.NextDouble() * 2 - 1)).ToArray();
        // Each answer from its own copy of the curve, whose bounds nothing has kept yet
        var fresh = points.Select(p => Wave(200).DistanceTo(p)).ToArray();
        var shared = Wave(200);
        var together = new double[points.Length];
        Parallel.For(0, points.Length, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => together[i] = shared.DistanceTo(points[i]));
        var again = points.Select(p => shared.DistanceTo(p)).ToArray();
        Assert.Equal(fresh, together);
        Assert.Equal(fresh, again);
    }
}
