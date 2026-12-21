// The RND4 review's attack (decision 99002): strict CrossesItself must never say Proved of a crossing, on the new
// carried path (non-periodic) or the old one (periodic).

using Kerf.Construction;
using Kerf.Engine;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

public class FaceFoldProofAttackTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // RationalLoop of FaceFoldProofTests, re-made: weights times c^i (a Möbius reparametrization of the Bézier: the same
    // curve, weights spread c^3 further), offset along x, then knots inserted.
    private static BSplineSurface Loop(double[] knots, double gap, double c, double offset)
    {
        double[] x = [0, 1.0 / 3, 2.0 / 3, 1], y = [0, 0.025, -0.05, 0.075], w = [0.16, 0.16, 0.16 + 1.0 / 3, 1.16], tw = [0, 0.16 / 3, 0.32 / 3, 1.16];
        var lift = (5 + gap) / 0.6;
        var flat = new Point3D[8];
        var ws = new double[8];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 2; j++)
            {
                flat[i * 2 + j] = P(offset + 10 * x[i] / w[i], 10 * y[i] / w[i], 5 * j + lift * tw[i] / w[i]);
                ws[i * 2 + j] = w[i] * Math.Pow(c, i);
            }
        var s = new BSplineSurface(new Grid<Point3D>(flat, 4, 2), [0, 1], [0, 1], [4, 4], [2, 2], 3, 1, weights: new Grid<double>(ws, 4, 2));
        foreach (var k in knots)
            s.InsertUKnot(k, 1, 0, true);
        return s;
    }

    // Parameter s of the reparametrized Bézier at the original t
    private static double Reparam(double t, double c) => t / (c * (1 - t) + t);

    public static IEnumerable<object[]> LoopCases()
    {
        double[][] knotSets = [[], [0.1, 0.2, 0.2 + 1e-10, 0.5, 0.8, 0.8 + 1e-10, 0.9], [0.2 - 1e-10, 0.2, 0.2 + 1e-10, 0.8 - 1e-10, 0.8, 0.8 + 1e-10]];
        foreach (var k in new[] { 0, 1, 2 })
            foreach (var c in new[] { 1.0, 10.0, 0.05 })
                foreach (var offset in new[] { 0.0, 1e6 })
                    foreach (var gap in new[] { -1e-3, -1e-7, -1e-10, 1e-10, 1e-7, 1e-3 })
                        yield return [k, c, offset, gap];
    }

    [Theory]
    [MemberData(nameof(LoopCases))]
    public void A_crossing_is_never_proved_on_the_carried_path(int knotSet, double c, double offset, double gap)
    {
        double[][] knotSets = [[], [0.1, 0.2, 0.2 + 1e-10, 0.5, 0.8, 0.8 + 1e-10, 0.9], [0.2 - 1e-10, 0.2, 0.2 + 1e-10, 0.8 - 1e-10, 0.8, 0.8 + 1e-10]];
        // knots in the reparametrized parameter
        var knots = knotSets[knotSet].Select(t => Reparam(t, c)).Distinct().ToArray();
        var s = Loop(knots, gap, c, offset);
        // Independent: the two passes' strips (the kernel's evaluator, not the proof's patches)
        var (s2, s8) = (Reparam(0.2, c), Reparam(0.8, c));
        var lowTop = s.Value(s2, 1);
        var highBottom = s.Value(s8, 0);
        var measured = highBottom.Z - lowTop.Z;
        var xy = Math.Sqrt(Math.Pow(lowTop.X - highBottom.X, 2) + Math.Pow(lowTop.Y - highBottom.Y, 2));
        var found = Surfaces.Folds(s).Value;
        output.WriteLine($"knots {knotSet} c {c} off {offset} gap {gap:G3}: measured {measured:G4} (xy {xy:G3}) -> {found.Outcome} {found.Reason}");
        if (gap < 0)
            Assert.NotEqual(SurfaceFoldOutcome.Proved, found.Outcome);
    }

    // A periodic lemniscate (Gerono) ruled 5 up z, its two passes at the origin lifted ±Z0 (rational, symmetric weights):
    // the strips [−Z0, 5 − Z0] and [Z0, 5 + Z0] meet iff 2·Z0 < 5. OCCT's conversion path (periodic) and its bound.
    private static BSplineSurface Lemniscate(double gap, double offset, double spread)
    {
        const int n = 16;
        double Weight(int k) => 1 + spread * (1 + Math.Cos(4 * Math.PI * k / n)) / 2;
        // Z0 for c = 1 at the node (P_{-1} + 4P_0 + P_1)/6, weighted
        double h = 2 * Math.PI / n;
        double z1 = (2 * Weight(1) * Math.Cos(h) + 4 * Weight(0)) / (2 * Weight(1) + 4 * Weight(0));
        var cz = (5 + gap) / 2 / z1;
        var flat = new Point3D[n * 2];
        var ws = new double[n * 2];
        for (int k = 0; k < n; k++)
        {
            var t = 2 * Math.PI * k / n;
            for (int j = 0; j < 2; j++)
            {
                flat[k * 2 + j] = P(offset + 10 * Math.Sin(t), 10 * Math.Sin(t) * Math.Cos(t), cz * Math.Cos(t) + 5 * j);
                ws[k * 2 + j] = Weight(k);
            }
        }
        return new BSplineSurface(new Grid<Point3D>(flat, n, 2), [.. Enumerable.Range(0, n + 1).Select(i => (double)i)], [0, 1],
                                  [.. Enumerable.Repeat(1, n + 1)], [2, 2], 3, 1, uPeriodic: true, weights: new Grid<double>(ws, n, 2));
    }

    public static IEnumerable<object[]> LemniscateCases()
    {
        foreach (var spread in new[] { 0.0, 5.0, 300.0 })
            foreach (var offset in new[] { 0.0, 1e6 })
                foreach (var gap in new[] { -1e-1, -1e-4, -1e-7, -1e-10, 1e-10, 1e-7, 1e-4, 1e-1 })
                    yield return [spread, offset, gap];
    }

    [Theory]
    [MemberData(nameof(LemniscateCases))]
    public void A_periodic_crossing_is_never_proved(double spread, double offset, double gap)
    {
        var s = Lemniscate(gap, offset, spread);
        Assert.True(s.IsUPeriodic);
        s.ParameterBounds(out var u0, out var u1, out _, out _);
        // Independently: the nodes at x = offset, y = 0 (two of them), their strips' z
        var nodes = new List<(double U, Point3D Bottom, Point3D Top)>();
        for (int i = 0; i < 64; i++)
        {
            var u = u0 + (u1 - u0) * i / 64;
            var b = s.Value(u, 0);
            if (Math.Abs(b.X - offset) < 1e-6 && Math.Abs(b.Y) < 1e-6)
                nodes.Add((u, b, s.Value(u, 1)));
        }
        Assert.Equal(2, nodes.Count);
        var (low, high) = nodes[0].Bottom.Z < nodes[1].Bottom.Z ? (nodes[0], nodes[1]) : (nodes[1], nodes[0]);
        var measured = high.Bottom.Z - low.Top.Z;
        var found = Surfaces.Folds(s).Value;
        output.WriteLine($"spread {spread} off {offset} gap {gap:G3}: measured {measured:G4} -> {found.Outcome} {found.Reason}");
        if (gap < 0)
            Assert.NotEqual(SurfaceFoldOutcome.Proved, found.Outcome);
    }
}
