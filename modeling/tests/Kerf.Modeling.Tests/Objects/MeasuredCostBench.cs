// The cost of the operations whose figures lane MSR measures on every span (decision 3516): each timed best of five after
// a warm-up, on ordinary cases, to compare branch and base: kernel/tools/timing-tests.sh runs that. That each succeeds is
// asserted in every run.
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class MeasuredCostBench(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // Every case made once: its operation succeeds (Value throws where it doesn't)
    [Fact]
    public void Every_case_succeeds()
    {
        int cases = 0;
        Each((name, run) =>
        {
            Assert.True(run() is not null, name);
            cases++;
        });
        Assert.Equal(12, cases);
    }

    [TimingFact]
    [Trait("Category", "Timing")]
    public void Costs() => Each(Measure);

    private void Measure(string name, Func<object?> run)
    {
        run();
        var best = double.MaxValue;
        for (int i = 0; i < 5; i++)
        {
            var watch = Stopwatch.StartNew();
            run();
            best = Math.Min(best, watch.Elapsed.TotalMilliseconds);
        }
        output.WriteLine(FormattableString.Invariant($"BENCH {name}: {best:F1} ms"));
    }

    private static Wire Ring(double r, double z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value]).Value;

    private static Wire Ellipse(double z, Vector3D x) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(P(0, 0, z), x, new Vector3D(0, 0, 1)), 12, 4))).Value]).Value;

    private static void Each(Action<string, Func<object?>> Time)
    {
        // Projection: a curve of nine spans onto a network surface z = x y / 10, along -z
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var face = NetworkSurface.Make(sections, rails).Value.Faces().Single();
        var curve = new Spline(P(1, 1, 20), P(3, 6, 20), P(5, 2, 20), P(7, 8, 20), P(9, 4, 20), P(9.5, 9, 20));
        Time("projection onto a network face", () => ProjectedCurve.Make(curve, [face], new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }).Value);
        var circle = ShapeFactory.Circle(new Circle3D(new Frame3D(P(5, 5, 20), new Direction3D(0, 0, 1)), 3)).Value;
        Time("projection of a circle", () => ProjectedCurve.Make(circle, [face], new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }).Value);
        // Section: that face and the plane x = 4, and a cylinder and a slanted plane
        var plane = Face.FromSurface(new PlaneSurface(new CoordinateSystem(P(4, 0, 0), new Direction3D(1, 0, 0), new Direction3D(0, 1, 0))), (new Interval(-1, 11), new Interval(-1, 11))).Value;
        Time("section of the network face and a plane", () => SectionCurve.Make(face, plane).Value);
        var cylinder = Face.FromSurface(new CylindricalSurface(new CoordinateSystem(Point3D.Origin, new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 5), (new Interval(0, 2 * Math.PI), new Interval(-10, 10))).Value;
        var slant = Face.FromSurface(new PlaneSurface(new CoordinateSystem(Point3D.Origin, new Direction3D(0.3, 0, 1), new Direction3D(1, 0, -0.3))), (new Interval(-20, 20), new Interval(-20, 20))).Value;
        Time("section of a cylinder and a slanted plane", () => SectionCurve.Make(cylinder, slant).Value);
        // Network surfaces: exact, and fitted within a tolerance
        IShape S(params Point3D[] p) => new Spline(p);
        double H(double x, double y) => 0.3 * Math.Sin(x / 4) * Math.Cos(y / 5);
        var ns = new[] { 0.0, 5, 10 }.Select(y => S([.. new[] { 0.0, 2.5, 5, 7.5, 10 }.Select(x => P(x, y, H(x, y)))])).ToList();
        var nr = new[] { 0.0, 5, 10 }.Select(x => S([.. new[] { 0.0, 2.5, 5, 7.5, 10 }.Select(y => P(x, y, H(x, y)))])).ToList();
        Time("network 3 x 3 exact", () => NetworkSurface.Make(ns, nr).Value);
        Time("network 3 x 3 fitted", () => NetworkSurface.Make(ns, nr, new NetworkSurfaceOptions { Fit = NetworkFit.WithinTolerance, Tolerance = 1e-3 }).Value);
        // Bridge
        var arc0 = ShapeFactory.Arc(new Circle3D(new Frame3D(P(0, 0, 0), new Direction3D(0, 0, 1)), 1), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value;
        var arc1 = ShapeFactory.Arc(new Circle3D(new Frame3D(P(4, 0, 0), new Direction3D(0, 0, 1)), 1), Angle.FromDegrees(90), Angle.FromDegrees(180)).Value;
        Time("bridge G3", () => BridgeCurve.Make(new BridgeEnd(arc0, 1.0) { Continuity = GeometricContinuity.G3 }, new BridgeEnd(arc1, 0.0) { Continuity = GeometricContinuity.G3 }).Value);
        // Lofts: turned ellipses (pairing), a vase (overshoot), a lone rail, a spline centerline
        Time("loft of turned ellipses", () => Kerf.Modeling.Operations.Loft([Ellipse(0, new Vector3D(1, 0, 0)), Ellipse(20, new Vector3D(0, 1, 0))]).Value);
        Time("loft of a vase", () => Kerf.Modeling.Operations.Loft([Ring(10, 0), Ring(20, 10), Ring(20, 20), Ring(10, 30)]).Value);
        Time("loft of a vase, NoOvershoot", () => Kerf.Modeling.Operations.Loft([Ring(10, 0), Ring(20, 10), Ring(20, 20), Ring(10, 30)], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot }).Value);
        var rail = new Spline([.. Enumerable.Range(0, 17).Select(j => { var z = 40.0 * j / 16; return P(10 + 4 * Math.Sin(Math.PI * z / 40), 0, z); })]);
        Time("loft along a lone rail", () => Kerf.Modeling.Operations.Loft([Ring(10, 0), Ring(10, 40)], new ModelLoftOptions { Rails = [new LoftRail(rail)] }).Value);
        var path = new Spline(P(0, 0, 0), P(20, 20, 10), P(40, -20, 20), P(60, 20, 0), P(80, 0, 40));
        var at = new[] { 0.0, 0.5, 1.0 }.Select(f => (Shape)(path.PlacementAt(f) * new Circle(2)).Faces()[0]).ToList();
        Time("loft along a spline centerline", () => Kerf.Modeling.Operations.Loft(at, new ModelLoftOptions { Centerline = path }).Value);
    }
}
