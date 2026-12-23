// Kerf: tests of distances to faces and edges with a crease inside them (decision 83601).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The truths come from the shapes' own points: a grid of every knot span, the best of it refined in windows that shrink,
/// with the creases among the tries. Any such point is an upper bound on the distance, whatever the refining missed.
/// </summary>
public class CreasedDistanceTests
{
    private sealed record Part(Shape Shape, Func<double, double, Point3D> At, double[] U, double[] V);

    private static Shape FaceOf(Surface s, double[] u, double[] v) => new MakeFace(s, u[0], u[^1], v[0], v[^1], 1e-7).Face();

    // Clamped, a corner at every knot (or, smooth, a plain joint; or a joint whose tangents only point alike)
    private static BSplineCurve3D Curve(Random random, int degree, bool rational, string joints, bool flat, out double[] knots)
    {
        int spans = random.Next(3, 8), deep = joints == "smooth" ? 1 : degree, count = degree + 1 + (spans - 1) * deep;
        double turn = 1 + 5 * random.NextDouble();
        Point3D[] poles = [.. Enumerable.Range(0, count).Select(i =>
        {
            double angle = turn * i / count, radius = 25 + 55 * random.NextDouble();
            return new Point3D(radius * Math.Cos(angle), radius * Math.Sin(angle), flat ? 0 : 30 * random.NextDouble());
        })];
        for (int i = degree; joints == "tangent" && i < count - 1; i += degree)
        {
            poles[i] = poles[i - 1].Translated(new Vector3D(poles[i - 1], poles[i + 1]) * (0.1 + 0.8 * random.NextDouble()));
        }

        knots = [.. Enumerable.Range(0, spans + 1).Select(i => i + (i > 0 && i < spans ? 0.4 * random.NextDouble() : 0))];
        int[] depths = [.. Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : deep)];
        return rational ? new BSplineCurve3D(poles, knots, depths, degree, false, [.. poles.Select(_ => Math.Pow(10, random.NextDouble() - 0.5))])
            : new BSplineCurve3D(poles, knots, depths, degree, false);
    }

    private static Part Make(string kind, Random random, int degree, bool rational, string joints)
    {
        switch (kind)
        {
            case "extrusion":
            {
                var s = new ExtrusionSurface(Curve(random, degree, rational, joints, random.Next(2) == 0, out double[] u), new Direction3D(0.2 * random.NextDouble(), 0, 1));
                double[] v = [-3, 10 + 40 * random.NextDouble()];
                return new Part(FaceOf(s, u, v), s.Evaluate, u, v);
            }

            case "revolution":
            {
                var c = Curve(random, degree, rational, joints, true, out double[] v);
                Point3D[] poles = [.. c.ControlPoints.Select(p => new Point3D(100 + p.X, 0, p.Y))];
                int[] depths = [.. Enumerable.Range(1, c.KnotCount).Select(c.Multiplicity)];
                var profile = rational ? new BSplineCurve3D(poles, v, depths, degree, false, [.. c.Weights]) : new BSplineCurve3D(poles, v, depths, degree, false);
                var s = new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
                double[] u = [.. Enumerable.Range(0, 7).Select(i => i * 0.8)];
                return new Part(FaceOf(s, u, v), s.Evaluate, u, v);
            }

            case "u" or "v" or "uv":
            {
                var (across, alongV) = (kind != "v", kind != "u");
                Curve(random, degree, false, joints, true, out double[] u);
                Curve(random, degree, false, joints, true, out double[] v);
                int[] Depths(double[] knots, bool sharp) => [.. knots.Select((_, i) => i == 0 || i == knots.Length - 1 ? degree + 1 : sharp && joints != "smooth" ? degree : 1)];
                int[] mu = Depths(u, across), mv = Depths(v, alongV);
                int nu = mu.Sum() - degree - 1, nv = mv.Sum() - degree - 1;
                var poles = new Point3D[nu * nv];
                for (int i = 0; i < poles.Length; i++)
                {
                    poles[i] = new Point3D(70 * (i / nv / (nu - 1.0) - 0.5) + 4 * random.NextDouble(), 70 * (i % nv / (nv - 1.0) - 0.5) + 4 * random.NextDouble(), 20 * random.NextDouble());
                }

                var s = new BSplineSurface(new Grid<Point3D>(poles, nu, nv), u, v, mu, mv, degree, degree, false, false);
                return new Part(FaceOf(s, u, v), s.Evaluate, u, v);
            }

            case "plane":
            {
                var s = new PlaneSurface(new Plane3D(new Point3D(0, 0, 0), new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5)));
                double[] at = [-15, 0, 15];
                return new Part(FaceOf(s, at, at), s.Evaluate, at, at);
            }

            default:
            {
                Curve3D c = kind == "line" ? new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5))
                    : Curve(random, degree, rational, joints, false, out _);
                double[] u = c is BSplineCurve3D spline ? [.. Enumerable.Range(1, spline.KnotCount).Select(spline.Knot)] : [0, 20, 40];
                return new Part(new MakeEdge(c, u[0], u[^1]).Edge(), (t, _) => c.Evaluate(t), u, [0]);
            }
        }
    }

    private static double[] Grid(double[] knots, int each) => knots.Length == 1 ? knots
        : [.. Enumerable.Range(0, knots.Length - 1).SelectMany(i => Enumerable.Range(0, each).Select(j => knots[i] + (knots[i + 1] - knots[i]) * j / each)), knots[^1]];

    // The least distance of the parts' own points that the grids and shrinking windows find: never less than the truth
    private static double Least(Part a, Part b)
    {
        double[][] knots = [a.U, a.V, b.U, b.V];
        int each = b.U.Length == 1 ? 12 : 6;
        var pa = (from u in Grid(a.U, each) from v in Grid(a.V, a.V.Length > 2 ? each : 16) select (U: u, V: v, P: a.At(u, v))).ToArray();
        var pb = (from u in Grid(b.U, each) from v in Grid(b.V, b.V.Length > 2 ? each : 16) select (U: u, V: v, P: b.At(u, v))).ToArray();
        var near = pa.Select(p =>
        {
            var q = pb.MinBy(q => q.P.DistanceSquaredTo(p.P));
            return (D: q.P.DistanceTo(p.P), X: new[] { p.U, p.V, q.U, q.V });
        }).OrderBy(p => p.D).ToList();
        double F(double[] x) => a.At(x[0], x[1]).DistanceTo(b.At(x[2], x[3]));
        double best = near[0].D;
        var tried = new List<double[]>();
        foreach (var (_, start) in near)
        {
            if (tried.Count == 5)
            {
                break;
            }

            if (tried.Any(t => Enumerable.Range(0, 2).All(i => Math.Abs(t[i] - start[i]) <= 0.06 * (knots[i][^1] - knots[i][0]))))
            {
                continue;
            }

            tried.Add(start);
            // From the sample with every parameter free, and with each held on its nearest knot
            for (int held = -1; held < 4; held++)
            {
                double[] x = [.. start];
                double[] h = [.. knots.Select(k => (k[^1] - k[0]) / 20)];
                if (held >= 0)
                {
                    (x[held], h[held]) = (knots[held].MinBy(k => Math.Abs(k - start[held])), 0);
                }

                double least = F(x);
                for (int k = 0; k < 400 && h.Max() > 1e-12; k++)
                {
                    double[] from = x;
                    for (int o = 0; o < 81; o++)
                    {
                        double[] y = [.. from.Select((t, i) => Math.Clamp(t + h[i] * (o / (int)Math.Pow(3, i) % 3 - 1), knots[i][0], knots[i][^1]))];
                        if (F(y) is var d && d < least)
                        {
                            (least, x) = (d, y);
                        }
                    }

                    h = ReferenceEquals(from, x) ? [.. h.Select(t => t * 0.5)] : h;
                }

                best = Math.Min(best, least);
            }
        }

        return best;
    }

    // Not longer than any pair of the shapes' points by more than is stated, and between two points of the shapes
    private static void AssertRight(string which, Shape a, Shape b, double least)
    {
        var result = a.Distance(b);
        Assert.True(result.IsSuccess, which);
        Assert.Empty(result.Diagnostics);
        double found = result.Value.Value;
        Assert.True(found <= least + result.Value.Uncertainty + 1e-6, $"{which}: {found:R}, a pair of points {least:R} apart, stated within {result.Value.Uncertainty:G3}");
        Assert.True(result.Value.Uncertainty <= 1e-3 * found + 2e-7, which);
        var pair = result.Value.Solutions[0];
        Assert.Equal(found, pair.PointOnA.DistanceTo(pair.PointOnB), 1e-6);
    }

    // 50.7899 is the least by the face's own points, just past its corner; before, the distance given was longer and called proved
    [Fact]
    public void ThePointNearestBesideACornerInsideAnExtrudedFaceIsFound()
    {
        var curve = new BSplineCurve3D([new Point3D(40, 90, 0), new Point3D(-10, -90, 0), new Point3D(40, 80, 0), new Point3D(-40, 90, 0)], [0, 1, 2, 3], [2, 1, 1, 2], 1, false);
        var part = new Part(FaceOf(new ExtrusionSurface(curve, new Direction3D(0, 0, 1)), [0, 3], [0, 20]), (u, v) => curve.Evaluate(u).Translated(new Vector3D(0, 0, v)), [0, 1, 2, 3], [0, 20]);
        var p = new Point3D(40, -100, 10);
        var distance = Vertex.VertexAt(p).Distance(part.Shape);
        Assert.Equal(50.7899, distance.Value.Value, 1e-4);
        AssertRight("corner", Vertex.VertexAt(p), part.Shape, Least(part, new Part(part.Shape, (_, _) => p, [0], [0])));
    }

    public static TheoryData<string, int, bool, string> Creased()
    {
        var data = new TheoryData<string, int, bool, string>();
        foreach (string kind in new[] { "extrusion", "revolution", "u", "v", "uv" })
        {
            foreach (int degree in new[] { 1, 2, 3, 5 })
            {
                foreach (string joints in degree == 1 ? new[] { "corner" } : ["corner", "tangent"])
                {
                    data.Add(kind, degree, false, joints);
                    if (kind is "extrusion" or "revolution")
                    {
                        data.Add(kind, degree, true, joints);
                    }
                }
            }
        }

        return data;
    }

    [Theory]
    [MemberData(nameof(Creased))]
    public void APointsDistanceToACreasedFaceIsTheLeast(string kind, int degree, bool rational, string joints)
    {
        var random = new Random(8360 + degree);
        for (int shape = 0; shape < 3; shape++)
        {
            Part part = Make(kind, random, degree, rational, joints);
            for (int i = 0; i < 8; i++)
            {
                // Near a crease, and anywhere
                Point3D on = part.At(part.U[random.Next(part.U.Length)], part.V[random.Next(part.V.Length)]);
                double wide = i < 5 ? 8 : 150;
                Point3D p = on.Translated(new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5) * wide);
                var vertex = Vertex.VertexAt(p);
                AssertRight($"{shape}.{i}", vertex, part.Shape, Least(part, new Part(vertex, (_, _) => p, [0], [0])));
            }
        }
    }

    [Theory]
    [InlineData("extrusion", "line")]
    [InlineData("extrusion", "edge")]
    [InlineData("extrusion", "plane")]
    [InlineData("extrusion", "extrusion")]
    [InlineData("revolution", "line")]
    [InlineData("revolution", "edge")]
    [InlineData("revolution", "plane")]
    [InlineData("u", "line")]
    [InlineData("v", "edge")]
    [InlineData("uv", "line")]
    [InlineData("uv", "plane")]
    [InlineData("edge", "edge")]
    [InlineData("edge", "line")]
    [InlineData("edge", "plane")]
    public void AnEdgesOrAFacesDistanceToACreasedOneIsTheLeast(string kind, string other)
    {
        var random = new Random(8361);
        for (int i = 0; i < 18; i++)
        {
            int degree = 1 + i % 3;
            Part a = Make(kind, random, degree, i % 2 == 1, degree > 1 && i % 4 == 0 ? "tangent" : "corner"), b = Make(other, random, 1 + i % 2, false, "corner");
            var by = new Vector3D(40 * (random.NextDouble() - 0.5), 40 * (random.NextDouble() - 0.5), 45 + 30 * random.NextDouble());
            var moved = new Part(b.Shape.Moved(new Placement(Transform3D.Translation(by))), (u, v) => b.At(u, v).Translated(by), b.U, b.V);
            var (first, second) = i % 2 == 0 ? (a.Shape, moved.Shape) : (moved.Shape, a.Shape);
            AssertRight($"{i}", first, second, Least(a, moved));
        }
    }

    // Both ways: every corner of the poles' bounds is a crease, and no joint that is smooth is, though it is as deep as one
    [Fact]
    public void CreasesAreWhereTheDerivativeJumpsAndNowhereElse()
    {
        static IReadOnlyList<double>? Of(Curve3D c, double from, double to) => PoleBounds.OfCurve(new MakeEdge(c, from, to).Edge())!.Creases?.All.U;
        var random = new Random(8362);
        foreach (int degree in new[] { 1, 2, 3, 5 })
        {
            var corner = Curve(random, degree, degree == 3, "corner", false, out double[] knots);
            Assert.Equal(knots[1..^1], Of(corner, knots[0], knots[^1]));
            if (degree > 1)
            {
                var tangent = Curve(random, degree, false, "tangent", false, out knots);
                Assert.Equal(knots[1..^1], Of(tangent, knots[0], knots[^1]));
                var smooth = Curve(random, degree, true, "smooth", false, out knots);
                Assert.Null(Of(smooth, knots[0], knots[^1]));
                // The same curve with each knot made as deep as the degree
                var deep = (BSplineCurve3D)smooth.Copy();
                for (int i = 2; i < deep.KnotCount; i++)
                {
                    deep.IncreaseMultiplicity(i, degree);
                }

                Assert.Null(Of(deep, knots[0], knots[^1]));
            }
        }

        // A bend of a ten-millionth is one still
        var bend = new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 1e-7, 0)], [0, 1, 2], [2, 1, 2], 1, false);
        Assert.Equal([1.0], Of(bend, 0, 2));
    }
}
