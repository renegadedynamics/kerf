// Review 3 of WFC: a region of contact narrower than the overlap test's step is refused (decision 3722)
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class WireframeCurveReview3Tests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);
    private static readonly Direction3D Z = new(0, 0, 1), X = new(1, 0, 0), Y = new(0, 1, 0);

    private static Face Plane(Point3D origin, Direction3D normal, Direction3D x, double u0, double u1, double v0, double v1) =>
        Face.FromSurface(new PlaneSurface(new CoordinateSystem(origin, normal, x)), (new Interval(u0, u1), new Interval(v0, v1))).Value;

    private static Face CylinderPart(Point3D origin, Direction3D axis, Direction3D x, double r, double a0, double a1, double v0, double v1) =>
        Face.FromSurface(new CylindricalSurface(new CoordinateSystem(origin, axis, x), r), (new Interval(a0, a1), new Interval(v0, v1))).Value;

    private void Say<T>(string what, Result<T> r)
    {
        output.WriteLine($"{what}: {(r.IsSuccess ? "success" : "FAILED")}; {string.Join(" | ", r.Diagnostics.Select(d => d.Code + ": " + d.Message))}");
        if (r.IsSuccess && r.Value is SectionCurve s)
            output.WriteLine($"   {s.Edge.StartPoint()} to {s.Edge.EndPoint()}; {s.Report}");
    }

    // An arc of radius r from the point `from` (its lowest, center straight above) turning toward +x or −x by `sweep` rad
    private static BoundedCurve3D Arc(Point3D bottom, double r, int toward, double sweep, bool endingAtBottom)
    {
        var c = bottom + new Vector3D(0, 0, r);
        foreach (var n in new[] { Y, new Direction3D(0, -1, 0) })
        {
            var circle = new CircleCurve3D(new Circle3D(new Frame3D(c, n), r));
            var x0 = circle.Evaluate(0) - c;
            var y0 = circle.Evaluate(Math.PI / 2) - c;
            var d = bottom - c;
            double t0 = Math.Atan2(d.Dot(y0), d.Dot(x0));
            if (Math.Sign(circle.Evaluate(t0 + 1e-3).X - bottom.X) != toward)
                continue;
            if (!endingAtBottom)
                return new TrimmedCurve3D(circle, t0, t0 + sweep);
            // Running down into the bottom: the other normal's circle, from bottom − sweep to bottom
            return null!;
        }
        throw new InvalidOperationException();
    }

    // z = 0 for x in [x0, x1], rising on circles of radius r tangent at each end (either may be left out)
    private static Face FlatBottom(double x0, double x1, double r, bool left, bool right)
    {
        var parts = new List<BoundedCurve3D>();
        if (left)
        {
            // From high on the left down to (x0, 0, 0): the arc turning toward −x, reversed
            var arc = Arc(P(x0, 0, 0), r, -1, 1.0, false);
            parts.Add((BoundedCurve3D)arc.Reversed());
        }
        parts.Add(new TrimmedCurve3D(new LineCurve3D(P(x0, 0, 0), X), 0, x1 - x0));
        if (right)
            parts.Add(Arc(P(x1, 0, 0), r, 1, 1.0, false));
        var joined = GeometryOperations.Join(parts, 1e-7).Value;
        var surface = new ExtrusionSurface(joined, Y);
        return Face.FromSurface(surface, (new Interval(joined.FirstParameter, joined.LastParameter), new Interval(-5, 5))).Value;
    }

    [Theory]
    [InlineData(-0.05, 0.05, true, true)]     // a flat strip 0.1 wide, far narrower than the 1/100 step (about 0.2)
    [InlineData(-0.5, 0.5, true, true)]       // 1 wide
    [InlineData(-8.0, 0.0, false, true)]      // flat over x ≤ 0, rising after
    [InlineData(-0.05, 0.05, false, true)]    // a short flat lip then rising
    public void V1_a_plane_against_a_surface_flat_over_part_of_it(double x0, double x1, bool left, bool right)
    {
        var face = FlatBottom(x0, x1, 3, left, right);
        output.WriteLine($"surface from {face.AsSurface().Evaluate(face.ParameterRange().UMin, 0)} to {face.AsSurface().Evaluate(face.ParameterRange().UMax, 0)}");
        var plane = Plane(P(0, 0, 0), Z, X, -9, 9, -5, 5);
        var made = SectionCurve.Make(plane, face);
        Say($"flat [{x0}, {x1}] left {left} right {right}", made);
        var near = SectionCurve.Make(plane, face, new SectionCurveOptions { Near = P(x1, 0, 0) });
        Say("  with near", near);
        Assert.True(made.IsFailure && near.IsFailure, "a region of contact given as a curve");
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    public void V2_a_cylinder_inside_a_slightly_larger_one_is_loud(double dr)
    {
        // Internally tangent along the line x = −1 (both through it)
        var inner = CylinderPart(P(0, 0, 0), Z, X, 1, 0, 2 * Math.PI, 0, 5);
        var outer = CylinderPart(P(dr, 0, 0), Z, X, 1 + dr, 0, 2 * Math.PI, 0, 5);
        var made = SectionCurve.Make(inner, outer);
        Say($"cylinder in cylinder dr {dr}", made);
        Assert.True(made.IsFailure || made.Value.Report.Exact);
        Assert.False(made.Diagnostics.Any(d => d.TryGetValue("overlap", out _)), "two cylinders of different radii are not one surface");
    }

    [Theory]
    [InlineData(null)]
    [InlineData(1e-2)]
    public void V3_a_small_cylinder_lying_on_a_plane(double? tol)
    {
        // Size about 1: the step is 0.01, the cylinder parts from the plane by 0.01² / 2r
        var cyl = CylinderPart(P(-0.3, 0, 0.2), X, Y, 0.2, 0, 2 * Math.PI, 0, 0.6);
        var made = SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -0.5, 0.5, -0.5, 0.5), cyl, new SectionCurveOptions { Tolerance = tol });
        Say($"small cylinder on a plane, tolerance {tol}", made);
        Assert.False(made.Diagnostics.Any(d => d.TryGetValue("overlap", out _)), "a cylinder on a plane is not one surface with it");
    }

    [TimingFact]
    [Trait("Category", "Timing")]
    public void Z_timings()
    {
        var cyl = CylinderPart(P(0, 0, -5), Z, X, 3, 0, 2 * Math.PI, 0, 10);
        var sphere = Face.FromSurface(new SphericalSurface(new CoordinateSystem(P(0, 0, 0), Z, X), 1), (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Value;
        var sections = new[] { 0.0, 5, 10 }.Select(y => (IShape)new Line(P(0, y, 0), P(10, y, y)));
        var rails = new[] { 0.0, 5, 10 }.Select(x => (IShape)new Line(P(x, 0, 0), P(x, 10, x)));
        var saddle = NetworkSurface.Make(sections, rails).Value.Faces().Single();
        var big = Face.FromSurface(new SphericalSurface(new CoordinateSystem(P(5, 5, 2.5), Z, X), 3), (new Interval(0, 2 * Math.PI), new Interval(-Math.PI / 2, Math.PI / 2))).Value;
        Part plate = new Box(100, 10, 2);
        foreach (var i in Enumerable.Range(0, 20))
            plate -= new Cylinder(0.05, 10).Moved(Placement.Translation(new Vector3D(-45.3 + 4.7 * i, 0, 0)));
        var top = plate.Faces().Where(f => Math.Abs(f.Center().Z - 1) < 1e-9).Single();
        var cases = new (string, Func<string>)[]
        {
            ("circle onto cylinder", () => ProjectedCurve.Make(ShapeFactory.Circle(new Circle3D(new Frame3D(P(0, 10, 0), Y), 1)).Value, [cyl], new ProjectionOptions { Direction = new Vector3D(0, -1, 0), Near = P(0, 10, 0) }).IsSuccess.ToString()),
            ("plane through sphere", () => SectionCurve.Make(Plane(P(0, 0, 0.5), Z, X, -5, 5, -5, 5), sphere).IsSuccess.ToString()),
            ("saddle and sphere", () => SectionCurve.Make(saddle, big).IsSuccess.ToString()),
            ("views curved", () => SectionCurve.FromViews(ShapeFactory.Circle(new Circle3D(new Frame3D(P(0, 0, 0), Z), 2)).Value, new Vector3D(0, 0, 1), ShapeFactory.Circle(new Circle3D(new Frame3D(P(0, 0, 0), Y), 2.5)).Value, new Vector3D(0, 1, 0), new SectionCurveOptions { Near = P(0, 0, 3) }).IsSuccess.ToString()),
            ("20 holes, no near", () => string.Join(",", ProjectedCurve.Make(ShapeFactory.Line(P(-50, 0, 5), P(50, 0, 5)).Value, [top], new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }).Diagnostics.Select(d => d.Message[..60]))),
            ("20 holes, near", () => ProjectedCurve.Make(ShapeFactory.Line(P(-50, 0, 5), P(50, 0, 5)).Value, [top], new ProjectionOptions { Direction = new Vector3D(0, 0, -1), Near = P(0.5, 0, 1) }) is { IsSuccess: true } r ? $"branches {r.Value.Report.Branches}" : "failed"),
        };
        foreach (var (name, run) in cases)
        {
            string said = run();
            var times = new List<double>();
            for (int i = 0; i < 5; i++)
            {
                var w = Stopwatch.StartNew();
                run();
                times.Add(w.Elapsed.TotalMilliseconds);
            }
            times.Sort();
            output.WriteLine($"{name}: {said}; median {times[2]:F1} ms");
        }
    }
}
