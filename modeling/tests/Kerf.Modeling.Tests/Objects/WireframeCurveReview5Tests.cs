// Review 5 of WFC: strips and bands at several tolerances, both orders, across a periodic seam: all loud (decision 94704)
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class WireframeCurveReview5Tests(ITestOutputHelper output)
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
            var arc = Arc(P(x0, 0, 0), r, -1, Math.Min(1.0, 3 / r), false);
            parts.Add((BoundedCurve3D)arc.Reversed());
        }
        parts.Add(new TrimmedCurve3D(new LineCurve3D(P(x0, 0, 0), X), 0, x1 - x0));
        if (right)
            parts.Add(Arc(P(x1, 0, 0), r, 1, Math.Min(1.0, 3 / r), false));
        var joined = GeometryOperations.Join(parts, 1e-7).Value;
        var surface = new ExtrusionSurface(joined, Y);
        return Face.FromSurface(surface, (new Interval(joined.FirstParameter, joined.LastParameter), new Interval(-5, 5))).Value;
    }



    // (1) A strip flat on the plane, between two gentle arcs of radius R: the outline lies inside both faces
    [Theory]
    [InlineData(1e-3, 1000.0)]
    [InlineData(5e-4, 1000.0)]
    [InlineData(1e-3, 100.0)]
    [InlineData(3e-3, 1000.0)]
    [InlineData(1e-3, 10000.0)]
    public void G1_a_strip_between_gentle_arcs(double w, double r)
    {
        var face = FlatBottom(-w / 2, w / 2, r, true, true);
        var plane = Plane(P(0, 0, 0), Z, X, -9, 9, -5, 5);
        foreach (var (name, made) in new[] { ("plane, strip", SectionCurve.Make(plane, face, new SectionCurveOptions { Near = P(0, 0, 0) })), ("strip, plane", SectionCurve.Make(face, plane, new SectionCurveOptions { Near = P(0, 0, 0) })) })
        {
            Say($"strip {w} between arcs r {r}: {name}", made);
            Assert.True(made.IsFailure, $"{name}: a shared strip given as a curve");
        }
    }

    // (1b) The strip at the face's edge, rising gently on one side
    [Theory]
    [InlineData(1e-3, 1000.0)]
    [InlineData(5e-4, 10000.0)]
    public void G2_a_one_sided_strip_rising_gently(double w, double r)
    {
        var face = FlatBottom(0, w, r, false, true);
        var plane = Plane(P(0, 0, 0), Z, X, -9, 9, -5, 5);
        var made = SectionCurve.Make(plane, face);
        Say($"one-sided strip {w} r {r}", made);
        var swapped = SectionCurve.Make(face, plane);
        Say($"  swapped", swapped);
        Assert.True(made.IsFailure && swapped.IsFailure);
    }

    // (2) A one-sided cylindrical band across the cylinder's seam (angle 0)
    [Theory]
    [InlineData(5e-4)]
    [InlineData(3e-3)]
    [InlineData(0.3)]
    public void P1_a_band_across_the_seam(double w)
    {
        double r = 3, a = w / r;
        var arc = new TrimmedCurve3D(new CircleCurve3D(new Circle3D(new Frame3D(P(0, 0, 0), Z), r)), 2 * Math.PI - a / 2, 2 * Math.PI + a / 2);
        var end = arc.Evaluate(arc.LastParameter);
        double at = a / 2;
        var line = new TrimmedCurve3D(new LineCurve3D(end, new Direction3D(-Math.Sin(at), Math.Cos(at), 0)), 0, 3);
        var joined = GeometryOperations.Join([arc, line], 1e-7).Value;
        var band = Face.FromSurface(new ExtrusionSurface(joined, Z), (new Interval(joined.FirstParameter, joined.LastParameter), new Interval(0, 5))).Value;
        var cyl = CylinderPart(P(0, 0, -1), Z, X, r, 0, 2 * Math.PI, 0, 7);
        var made = SectionCurve.Make(cyl, band);
        Say($"band {w} across the seam", made);
        var swapped = SectionCurve.Make(band, cyl);
        Say($"  swapped", swapped);
        Assert.True(made.IsFailure && swapped.IsFailure);
    }

    // (3) W1 and W2 at other tolerances, both orders
    [Theory]
    [InlineData(1e-6, 5e-6)]
    [InlineData(1e-6, 5e-4)]
    [InlineData(1e-3, 5e-3)]
    [InlineData(1e-3, 2e-3)]
    [InlineData(1e-3, 5e-4)]
    public void T1_strips_at_other_tolerances(double tol, double w)
    {
        var o = new SectionCurveOptions { Tolerance = tol };
        var face = FlatBottom(0, w, 3, false, true);
        var plane = Plane(P(0, 0, 0), Z, X, -9, 9, -5, 5);
        var one = SectionCurve.Make(plane, face, o);
        var two = SectionCurve.Make(face, plane, o);
        Say($"tol {tol} strip {w}", one);
        Say($"  swapped", two);
        double r = 3, a = w / r;
        var arc = new TrimmedCurve3D(new CircleCurve3D(new Circle3D(new Frame3D(P(0, 0, 0), Z), r)), 0, a);
        var line = new TrimmedCurve3D(new LineCurve3D(arc.Evaluate(a), new Direction3D(-Math.Sin(a), Math.Cos(a), 0)), 0, 3);
        var joined = GeometryOperations.Join([arc, line], 1e-7).Value;
        var band = Face.FromSurface(new ExtrusionSurface(joined, Z), (new Interval(joined.FirstParameter, joined.LastParameter), new Interval(0, 5))).Value;
        var cyl = CylinderPart(P(0, 0, -1), Z, X, r, -1, 1, 0, 7);
        var three = SectionCurve.Make(cyl, band, o);
        var four = SectionCurve.Make(band, cyl, o);
        Say($"tol {tol} band {w}", three);
        Say($"  swapped", four);
        if (w > tol)
            Assert.True(one.IsFailure && two.IsFailure && three.IsFailure && four.IsFailure);
    }
}
