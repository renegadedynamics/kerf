// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Intersection.TwoD;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// How densely decision 99601's rule reads a stretch (the second review of lane OFX): against a reading of its own at
/// 10,000 places, of splines y = f(x) on the line y = 0. The rule's walk first doubled its step and read 15 places between
/// two points, so it stepped over a lens however deep and lost the crossings beside it; it reads every span of both edges
/// now. And points are on one stretch only on one pass of the second edge.
/// </summary>
public class SharedStretchReadingTests
{
    // twice the two edges' tolerances and the two sections' fits, for edges as MakeEdge makes them: the rule's "together"
    private const double Within = 8e-7;

    private sealed record Read(double[] T1, double[] T2, bool[] Dropped, int[] Turn);

    // The 2D intersection as EdgeInter makes it, and the rule on its points
    private static Read Rule(Edge e1, Edge e2, Face face)
    {
        var c1 = new EdgeCurveAdaptor(e1, face);
        var c2 = new EdgeCurveAdaptor(e2, face);
        Curve2D p1 = Tool.CurveOnSurface(e1, face, out double f1, out double l1)!, p2 = Tool.CurveOnSurface(e2, face, out double f2, out double l2)!;
        GInter found = new(new CurveAdaptor2D(p1, f1, l1), new CurveAdaptor2D(p2, f2, l2), 1e-7, 1e-7);
        double[] t1 = new double[found.PointCount], t2 = new double[found.PointCount];
        for (int i = 0; i < t1.Length; i++)
        {
            t1[i] = found.Point(i + 1).ParamOnFirst();
            t2[i] = found.Point(i + 1).ParamOnSecond();
        }
        bool[] dropped = Inter2d.OnSharedStretches(e1, e2, c1, c2, p1, p2, t1, t2, 1e-6, out int[] turn);
        return new Read(t1, t2, dropped, turn);
    }

    private static Face Plane(double half) => new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), -half, half, -half, half).Face();

    private static Edge Line(double x1, double y1, double x2, double y2) => new MakeEdge(new Point3D(x1, y1, 0), new Point3D(x2, y2, 0)).Edge();

    // y = f(x) as a cubic spline: its control points' heights, at the knots' Greville points, so x is the parameter
    private static BSplineCurve3D Graph(double[] knots, double[] heights, double[]? weights = null)
    {
        int n = knots.Length + 2;
        double[] flat = [knots[0], knots[0], knots[0], .. knots, knots[^1], knots[^1], knots[^1]];
        var poles = new Point3D[n];
        for (int i = 0; i < n; i++)
        {
            poles[i] = new Point3D((flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3, heights[i], 0);
        }
        int[] multiplicities = new int[knots.Length];
        Array.Fill(multiplicities, 1);
        multiplicities[0] = multiplicities[^1] = 4;
        return weights is null ? new BSplineCurve3D(poles, knots, multiplicities, 3) : new BSplineCurve3D(poles, knots, multiplicities, 3, false, weights);
    }

    // The reading of its own: the runs on which |y| is within "together", along the spline's parameter from a to b at
    // 10,000 places. Of the points the intersection found on a run left to opposite sides, an odd number must be kept, with
    // the run's turn where one is stated; of those on a run left to the side it came from, an even number, if there are
    // several. Returns the crossings lost, the touches kept, the wrong turns, and the first of them in words.
    private static (int Lost, int Touches, int WrongTurns, string First) Judge(Read read, double[] t, Func<double, double> y, double a, double b, int turnSign)
    {
        const int Places = 10000;
        int lost = 0, touches = 0, wrong = 0;
        string first = "";
        for (int i = 0; i <= Places;)
        {
            double at = a + (b - a) * i / Places;
            if (Math.Abs(y(at)) > Within)
            {
                i++;
                if (i <= Places)
                {
                    // a crossing between two places, both apart
                    double next = a + (b - a) * i / Places;
                    if (Math.Abs(y(next)) > Within && y(at) * y(next) < 0)
                    {
                        Check(at, next, Math.Sign(y(at)), Math.Sign(y(next)));
                    }
                }
                continue;
            }
            int from = i;
            while (i <= Places && Math.Abs(y(a + (b - a) * i / Places)) <= Within)
            {
                i++;
            }
            if (from > 0 && i <= Places)
            {
                double low = a + (b - a) * (from - 1) / Places, high = a + (b - a) * i / Places;
                Check(low, high, Math.Sign(y(low)), Math.Sign(y(high)));
            }
        }
        return (lost, touches, wrong, first);

        void Check(double low, double high, int sideBefore, int sideAfter)
        {
            var found = Enumerable.Range(0, t.Length).Where(k => t[k] >= low - 1e-12 && t[k] <= high + 1e-12).ToList();
            var kept = found.Where(k => !read.Dropped[k]).ToList();
            string what = FormattableString.Invariant($"run [{low:G6}, {high:G6}] sides {sideBefore} to {sideAfter}: {found.Count} points, {kept.Count} kept, turns {string.Join(",", kept.Select(k => read.Turn[k]))}");
            if (found.Count == 0)
            {
                return;
            }
            if (sideBefore != sideAfter && kept.Count % 2 == 0)
            {
                lost++;
                first = first == "" ? "lost: " + what : first;
            }
            else if (sideBefore != sideAfter && kept.Any(k => read.Turn[k] != 0 && read.Turn[k] != sideAfter * turnSign))
            {
                wrong++;
                first = first == "" ? "wrong turn: " + what : first;
            }
            else if (sideBefore == sideAfter && kept.Count % 2 == 1 && found.Count > 1)
            {
                touches++;
                first = first == "" ? "touch kept: " + what : first;
            }
        }
    }

    // The rule on a spline and the line y = 0, the spline first and then the line first, judged
    private static (int Lost, int Touches, int WrongTurns, string First) Attack(BSplineCurve3D graph, double from, double to)
    {
        Face face = Plane(50);
        Edge spline = new MakeEdge(graph).Edge(), axis = Line(from - 1, 0, to + 1, 0);
        int lost = 0, touches = 0, wrong = 0;
        string first = "";
        foreach (bool lineFirst in new[] { false, true })
        {
            Read read = lineFirst ? Rule(axis, spline, face) : Rule(spline, axis, face);
            (int l, int t, int w, string f) = Judge(read, lineFirst ? read.T2 : read.T1, x => graph.Value(x).Y, from, to, lineFirst ? -1 : 1);
            lost += l;
            touches += t;
            wrong += w;
            first = first == "" && f != "" ? (lineFirst ? "line first, " : "spline first, ") + f : first;
        }
        return (lost, touches, wrong, first);
    }

    // The walk over a lens (the review's case): the spline crosses the line within the noise, the two run on together with
    // no more points found for the quiet length, bound a lens of the given width and depth (up to 12,000 times "together"),
    // and cross. The walk from the last point, its step doubled past the lens, read the far side of the second crossing as
    // the stretch's end: both crossings were lost in every run with a quiet length of 2 and a lens 0.1 wide, and one of the
    // two with 0.5 and 0.5 (the wrong parity). Ten runs each, the quiet length a tenth more each time, both edges first
    [Theory]
    [InlineData(0.5, 0.02, 1e-2)]
    [InlineData(0.5, 0.5, 1e-2)]
    [InlineData(0.5, 0.5, 3e-6)]
    [InlineData(2.0, 0.1, 1e-2)]
    [InlineData(2.0, 0.02, 3e-6)]
    [InlineData(8.0, 0.5, 1e-4)]
    [InlineData(8.0, 0.02, 1e-5)]
    public void A_lens_a_way_after_the_points_keeps_its_crossings(double quiet, double width, double depth)
    {
        for (int k = 0; k < 10; k++)
        {
            double noise = 1.5e-7, q = width / 5, z = 1.5 + quiet * (1 + 0.1 * k);
            double[] knots = [-3, -1.5, 0, 0.3, 0.6, 0.9, 1.2, 1.5, z - 2 * q, z - q, z, z + q, z + 2 * q, z + 3 * q, z + 4 * q, z + 5 * q, z + 7 * q, z + 4, z + 6];
            double[] heights = [-1, -.5, -.1, -noise, noise, -noise, noise, -noise, noise, noise, noise, noise, depth, depth, depth, -depth, -depth, -depth, -.1, -.5, -1];
            (int lost, int touches, int wrong, string first) = Attack(Graph(knots, heights), -3, z + 6);
            Assert.True(lost + touches + wrong == 0, $"k = {k}: {first}");
        }
    }

    // A lens right after a stretch with several points on it, down to a depth just over "together" (the review's case: at
    // 1e-6 every run lost a crossing)
    [Theory]
    [InlineData(1e-6, 0.03)]
    [InlineData(1e-6, 0.3)]
    [InlineData(2e-6, 0.3)]
    [InlineData(1e-4, 0.1)]
    public void A_lens_after_a_stretch_keeps_its_crossings(double depth, double width)
    {
        for (int k = 0; k < 12; k++)
        {
            double q = width / 4, noise = 1.5e-7;
            double[] knots = [-3, -1.5, 0, 0.4, 0.8, 1.2, 1.6 + 0.02 * k, 2, 2 + q, 2 + 2 * q, 2 + 3 * q, 2 + 4 * q, 2 + 6 * q, 6, 8];
            double[] heights = [-1, -.5, -.1, -noise, noise, -noise, noise, -noise, noise, depth, depth, -depth, -depth, -.1, -.5, -.8, -1];
            (int lost, int touches, int wrong, string first) = Attack(Graph(knots, heights), -3, 8);
            Assert.True(lost + touches + wrong == 0, $"k = {k}: {first}");
        }
    }

    // Four hundred random splines on a line (the review's attack, its seed): 6 to 35 spans, stretches within the noise,
    // lenses from 1e-6 to 1e-4 deep, crossings of 0.01 and 0.3, the knots even or uneven by up to 300 times, the weights
    // none or from 0.1 to 10. Before, 2 to 7 of the 800 readings of the last three lost a crossing and 2 to 4 of each kept
    // a touch
    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void Random_splines_on_a_line_lose_no_crossing(bool uneven, bool rational)
    {
        var random = new Random(12345);
        var failures = new List<string>();
        for (int c = 0; c < 400; c++)
        {
            int spans = 6 + random.Next(30);
            double[] knots = new double[spans + 1];
            for (int i = 1; i <= spans; i++)
            {
                knots[i] = knots[i - 1] + (uneven ? Math.Pow(10, -2.5 * random.NextDouble()) : 1);
            }
            double length = knots[^1];
            for (int i = 0; i <= spans; i++)
            {
                knots[i] *= 10 / length;
            }
            double[] heights = new double[spans + 3];
            double[]? weights = rational ? new double[spans + 3] : null;
            int mode = 0, sign = 1;
            for (int i = 0; i < heights.Length; i++)
            {
                if (random.Next(4) == 0)
                {
                    mode = random.Next(4);
                }
                if (random.Next(3) == 0)
                {
                    sign = -sign;
                }
                double size = mode switch { 0 => 1.5e-7, 1 => Math.Pow(10, -6 + 2 * random.NextDouble()), 2 => 1e-2, _ => 0.3 };
                heights[i] = sign * size * (0.3 + 0.7 * random.NextDouble());
                if (weights is not null)
                {
                    weights[i] = Math.Pow(10, 2 * random.NextDouble() - 1);
                }
            }
            (int lost, int touches, int wrong, string first) = Attack(Graph(knots, heights, weights), 0, 10);
            if (lost + touches + wrong > 0)
            {
                failures.Add($"case {c}: {first}");
            }
        }
        Assert.True(failures.Count == 0, string.Join("\n", failures.Take(6)));
    }

    // Where the second edge passes twice through one place (a loop's node) and the first crosses it there, the two points
    // have one parameter on the first edge and two on the second: two crossings, one of each pass, with opposite turns,
    // whichever edge comes first. Grouped by the first edge's parameter alone they were one stretch, and what was kept
    // turned on the order of the arguments. And an arc a hair short of a turn, crossed at its two ends: two crossings too
    [Fact]
    public void Where_the_second_edge_passes_twice_each_pass_has_its_crossing()
    {
        Face face = Plane(50);
        Edge loop = new MakeEdge(new BezierCurve3D([new Point3D(-3, -3, 0), new(9, 3, 0), new(0, 9, 0), new(-9, 3, 0), new(3, -3, 0)])).Edge();
        var curve = new EdgeCurveAdaptor(loop);
        // the node: on x = 0 by symmetry
        double low = 0.01, high = 0.45;
        for (int i = 0; i < 200; i++)
        {
            double middle = 0.5 * (low + high);
            if (curve.Value(middle).X < 0)
            {
                low = middle;
            }
            else
            {
                high = middle;
            }
        }
        double y = curve.Value(low).Y;
        foreach (double angle in new[] { 0.0, 0.3 })
        {
            Edge line = Line(-8 * Math.Cos(angle), y - 8 * Math.Sin(angle), 8 * Math.Cos(angle), y + 8 * Math.Sin(angle));
            foreach (bool loopFirst in new[] { false, true })
            {
                Read read = loopFirst ? Rule(loop, line, face) : Rule(line, loop, face);
                Assert.Equal(2, read.T1.Length);
                Assert.Equal([false, false], read.Dropped);
                Assert.Equal(-1, read.Turn[0] * read.Turn[1]);
                // the loop's first pass (t = 0.077) goes up and to the right through the line: the same turn for the pass in both orders
                double[] onLoop = loopFirst ? read.T1 : read.T2;
                int firstPass = onLoop[0] < onLoop[1] ? 0 : 1;
                Assert.Equal(loopFirst ? 1 : -1, read.Turn[firstPass]);
            }
        }
        Edge arc = new MakeEdge(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5), 1e-8, 2 * Math.PI - 1e-8).Edge();
        Read ends = Rule(Line(-9, 0, 9, 0), arc, face);
        Assert.Equal(2, ends.Dropped.Count(d => !d));
    }

    // The reading is stopped by a cancel, a stretch at a time and as it walks: two splines of 400 spans fitted twice, 60 points
    [Fact]
    public void The_reading_obeys_a_cancel()
    {
        double[] knots = [.. Enumerable.Range(0, 401).Select(i => 10.0 * i / 400)];
        double[] heights = [.. Enumerable.Range(0, 403).Select(i => Math.Sin(i * 6.0 / 400))];
        Edge a = new MakeEdge(Graph(knots, heights)).Edge(), b = new MakeEdge(Graph(knots, [.. heights.Select((h, i) => h + 5e-8 * (i % 2))])).Edge();
        double[] t = [.. Enumerable.Range(1, 60).Select(i => 10.0 * i / 61)];
        bool[] dropped = Inter2d.OnSharedStretches(a, b, new EdgeCurveAdaptor(a), new EdgeCurveAdaptor(b), null, null, t, t, 1e-6, out _);
        Assert.All(dropped, Assert.True);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        using (Cancellation.Use(cancelled.Token))
        {
            Assert.ThrowsAny<OperationCanceledException>(() => Inter2d.OnSharedStretches(a, b, new EdgeCurveAdaptor(a), new EdgeCurveAdaptor(b), null, null, t, t, 1e-6, out _));
        }
    }
}
