// ASR review: an independent dense check of the edges EdgeFigures calls understated, and of ones it doesn't.
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Brep;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using Xunit.Abstractions;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

public class AsrReviewSpotCheckTests(ITestOutputHelper output)
{
    private static double D(Point3D a, Point3D b) => Math.Sqrt((a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) + (a.Z - b.Z) * (a.Z - b.Z));

    private static List<(Edge Edge, List<Face> Faces)> EdgesAndFaces(Shape shape)
    {
        var byEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var order = new List<Edge>();
        foreach (Face face in shape.SubShapes<Face>())
            foreach (Edge edge in face.SubShapes<Edge>())
            {
                if (!byEdge.TryGetValue(edge, out var list))
                {
                    byEdge[edge] = list = [];
                    order.Add(edge);
                }

                if (!list.Any(f => f.IsSame(face)))
                    list.Add(face);
            }

        return [.. order.Select(e => (e, byEdge[e]))];
    }

    // Brute force: 40000 even parameters of the edge, and closer and closer about each of the eight highest of the places
    // higher than their neighbors (a peak can be narrower than the even step); |C(t) - S(p(t))| largest, and at that t the distance from S(p(t)) to the
    // 3D curve's nearest point (parametrisation-free: a dense search over the 3D curve then a local refine)
    private static (double SameParam, double Geometric, double At) Brute(Edge edge, Face face)
    {
        Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
        Surface surface = Tool.Surface(face)!;
        double worst = 0, at = first;
        bool closed = Tool.IsClosed(edge, face);
        double worstGeo = 0;
        for (int side = 0; side < (closed ? 2 : 1); side++)
        {
            Curve2D pc = Tool.CurveOnSurface(side == 0 ? edge : edge.Reversed(), face, out _, out _)!;
            double Off(double t)
            {
                var uv = pc.Evaluate(t);
                return D(curve.Evaluate(t), surface.Evaluate(uv.X, uv.Y));
            }

            const int n = 40000;
            var even = Enumerable.Range(0, n + 1).Select(i => Off(first + (last - first) * i / n)).ToArray();
            double sideWorst = 0, sideAt = first;
            foreach (int i in Enumerable.Range(0, n + 1)
                         .Where(i => (i == 0 || even[i] >= even[i - 1]) && (i == n || even[i] >= even[i + 1]))
                         .OrderByDescending(i => even[i]).Take(8))
            {
                double about = first + (last - first) * i / n, high = even[i];
                for (double reach = (last - first) / n; reach > 1e-12 * (last - first); reach /= 20)
                {
                    double middle = about;
                    for (int k = -200; k <= 200; k++)
                    {
                        double t = Math.Clamp(middle + reach * k / 200, first, last), d = Off(t);
                        if (d > high)
                            (high, about) = (d, t);
                    }
                }

                if (high > sideWorst)
                    (sideWorst, sideAt) = (high, about);
            }

            var q = pc.Evaluate(sideAt);
            Point3D s = surface.Evaluate(q.X, q.Y);
            double best = double.MaxValue, bestT = first;
            const int m = 40000;
            for (int i = 0; i <= m; i++)
            {
                double t = first + (last - first) * i / m;
                double d = D(curve.Evaluate(t), s);
                if (d < best)
                {
                    best = d;
                    bestT = t;
                }
            }

            double h = (last - first) / m;
            for (int k = 0; k < 60; k++)
            {
                double a = Math.Max(first, bestT - h), b = Math.Min(last, bestT + h);
                double da = D(curve.Evaluate(a), s), db = D(curve.Evaluate(b), s);
                if (da < best) { best = da; bestT = a; }
                if (db < best) { best = db; bestT = b; }
                h /= 2;
            }

            if (sideWorst > worst)
            {
                worst = sideWorst;
                at = sideAt;
                worstGeo = best;
            }
        }

        return (worst, worstGeo, at);
    }

    private void Check(string name, Shape shape, int top, bool understated)
    {
        var lying = new List<(EdgeFigure Fig, List<Face> Faces)>();
        var sound = new List<(EdgeFigure Fig, List<Face> Faces)>();
        foreach (var (edge, faces) in EdgesAndFaces(shape))
        {
            var figure = EdgeFigures.Of(edge, faces).Value;
            if (figure.IsUnderstated)
                lying.Add((figure, faces));
            else if (figure.Distance.IsStated && Tool.SameParameter(edge))
                sound.Add((figure, faces));
        }

        output.WriteLine($"{name}: {lying.Count} understated, {sound.Count} not");
        Assert.Equal(understated, lying.Count > 0);
        Assert.NotEmpty(sound);
        // One not called understated isn't farther from its faces than its tolerance: the closest to it by their figures
        foreach (var (fig, faces) in sound.OrderByDescending(l => l.Fig.Distance.Value / l.Fig.Tolerance).Take(20))
        {
            double worst = faces.Max(f => Brute(fig.Edge, f).SameParam);
            output.WriteLine($"  sound: {fig.Distance} tol {fig.Tolerance:R}: brute same-param {worst:R}");
            Assert.True(worst <= fig.Tolerance, $"{name}: {worst:R} found, past the tolerance {fig.Tolerance:R}, and not called understated");
        }

        foreach (var (fig, faces) in lying.OrderByDescending(l => l.Fig.Distance.Value / l.Fig.Tolerance).Take(top)
                                          .Concat(lying.OrderBy(l => l.Fig.Distance.Value / l.Fig.Tolerance).Take(2)))
        {
            var curve = Tool.Curve(fig.Edge, out _, out _)!;
            var worst = faces.Select(f => (f, b: Brute(fig.Edge, f))).MaxBy(x => x.b.SameParam);
            output.WriteLine($"  {fig.Distance.Value:R} vs tol {fig.Tolerance:R} {fig.Reason}; {fig.Distance} tol {fig.Tolerance:G6} ({curve.GetType().Name} on {Tool.Surface(worst.f)!.GetType().Name}, {faces.Count} faces): "
                             + $"brute same-param {worst.b.SameParam:R}; gap to 3D curve there {worst.b.Geometric:G6}");
            Assert.True(worst.b.SameParam > fig.Tolerance, $"{name}: called understated, and no more than {worst.b.SameParam:R} found against {fig.Tolerance:R}");
        }
    }

    [Fact]
    public void As1_motor_and_tr9_have_no_understated_edge()
    {
        foreach (var file in new[] { "as1_motor.step", "tr9_r1001-ec.stp" })
        {
            string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "step", file);
            if (!File.Exists(path))
            {
                output.WriteLine($"missing {path}");
                continue;
            }

            Check(file, Step.Read(path).Value.ToShape().Value, 3, understated: false);
        }
    }

    [Fact]
    public void Near_tangent_fuse_understated_edges_confirmed()
    {
        var x = new Direction3D(1, 0, 0);
        Shape a = Solid.Cylinder(5, 40, new Frame3D(new Point3D(0, 0, -20), new Direction3D(0, 0, 1), x)).Value.Shape;
        foreach (var (o, d) in new[] { (new Point3D(2 + 1e-6, 20, 0), new Direction3D(0, -1, 0)), (new Point3D(2 + 1e-6, -20, 0), new Direction3D(0, 1, 0)) })
        {
            Shape b = Solid.Cylinder(3, 40, new Frame3D(o, d, x)).Value.Shape;
            Check($"near-tangent {d}", BooleanOperations.Fuse([a], [b]).Value.Shape, 4, understated: true);
            Check($"near-tangent swapped {d}", BooleanOperations.Fuse([b], [a]).Value.Shape, 4, understated: true);
        }
    }
}
