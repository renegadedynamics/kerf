// Review 4 of WFC: thin one-sided shared strips refused in either order (decision 94704)
using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class WireframeCurveReview4Tests(ITestOutputHelper output)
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


    // A plane z = 0 against a face flat on it over x in [0, w] (its edge at x = 0), rising beyond on a circle of radius 3
    [Theory]
    [InlineData(2e-4)]
    [InlineData(5e-4)]
    [InlineData(9e-4)]
    [InlineData(1.5e-3)]
    [InlineData(3e-3)]
    [InlineData(6e-3)]
    [InlineData(2.5e-2)]
    public void W1_a_one_sided_flat_strip_of_width(double w)
    {
        var face = FlatBottom(0, w, 3, false, true);
        var plane = Plane(P(0, 0, 0), Z, X, -9, 9, -5, 5);
        var made = SectionCurve.Make(plane, face);
        Say($"one-sided strip {w}", made);
        var swapped = SectionCurve.Make(face, plane);
        Say($"  swapped", swapped);
        Assert.True(made.IsFailure && swapped.IsFailure, "a shared strip given as a curve");
        // The same verdict in both orders
        Assert.Equal(made.Diagnostics.First(d => d.IsError).Code, swapped.Diagnostics.First(d => d.IsError).Code);
    }

    // A cylinder r = 3 about z against a face on it over an arc of length w from its edge, then running off on the tangent
    [Theory]
    [InlineData(5e-4)]
    [InlineData(3e-3)]
    public void W2_a_one_sided_cylindrical_band(double w)
    {
        double r = 3, a = w / r;
        var arc = new TrimmedCurve3D(new CircleCurve3D(new Circle3D(new Frame3D(P(0, 0, 0), Z), r)), 0, a);
        var end = arc.Evaluate(a);
        var tangent = new Direction3D(-Math.Sin(a), Math.Cos(a), 0);
        var line = new TrimmedCurve3D(new LineCurve3D(end, tangent), 0, 3);
        var joined = GeometryOperations.Join([arc, line], 1e-7).Value;
        var band = Face.FromSurface(new ExtrusionSurface(joined, Z), (new Interval(joined.FirstParameter, joined.LastParameter), new Interval(0, 5))).Value;
        var cyl = CylinderPart(P(0, 0, -1), Z, X, r, -1, 1, 0, 7);
        var made = SectionCurve.Make(cyl, band);
        Say($"cylindrical band {w}", made);
        Assert.True(made.IsFailure, "a shared band given as a curve");
        var swapped = SectionCurve.Make(band, cyl);
        Say($"  swapped", swapped);
        Assert.Equal(made.IsFailure, swapped.IsFailure);
        Assert.Equal(made.Diagnostics.First(d => d.IsError).Code, swapped.Diagnostics.First(d => d.IsError).Code);
    }

    // Coplanar or coaxial overlaps off by a hair: 1e-9 apart, or tilted by 1e-10
    [Theory]
    [InlineData(1e-9, 0)]
    [InlineData(3e-9, 0)]
    [InlineData(1e-8, 0)]
    [InlineData(0, 1e-10)]
    public void N1_an_overlap_with_noise(double lift, double tilt)
    {
        var a = Plane(P(0, 0, 0), Z, X, -10, 10, -10, 10);
        var n = new Direction3D(-tilt, 0, 1);
        foreach (var (name, b) in new[]
                 {
                     ("strip", Plane(P(0, 0, lift), n, X, 9.5, 30, -10, 10)),
                     ("corner", Plane(P(0, 0, lift), n, X, 9.5, 30, 9.5, 30)),
                     ("half", Plane(P(0, 0, lift), n, X, 0, 30, -10, 10)),
                 })
        {
            var made = SectionCurve.Make(a, b);
            Say($"{name} lift {lift} tilt {tilt}", made);
            Assert.True(made.IsFailure, $"{name}: an overlap given as a curve");
        }
        var c = SectionCurve.Make(CylinderPart(P(0, 0, 0), Z, X, 3, 0, 3, 0, 10), CylinderPart(P(0, 0, 0), Z, X, 3 + lift, 2.9, 6, 0, 10));
        Say($"cylinder band r + {lift}", c);
        Assert.True(c.IsFailure, "co-cylindrical overlap given as a curve");
    }

    [Fact]
    public void B1_tangent_sections_along_face_boundaries()
    {
        var cyl = CylinderPart(P(-3, 0, 1), X, Y, 1, 0, 2 * Math.PI, 0, 6);
        Say("cylinder along a plane's edge", SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, 0, 5), cyl));
        Say("cylinder 5e-5 inside the edge", SectionCurve.Make(Plane(P(0, 0, 0), Z, X, -5, 5, 5e-5, 5), cyl));
        // A quarter cylinder fillet face and its neighbouring plane, sharing their tangent edge
        var fillet = CylinderPart(P(-3, 0, 1), X, Y, 1, Math.PI, 1.5 * Math.PI, 0, 6);
        var floor = Plane(P(0, 0, 0), Z, X, -3, 3, 0, 5);
        var made = SectionCurve.Make(fillet, floor);
        Say("fillet against its floor (common edge)", made);
        Part box = new Box(20, 20, 10);
        var rounded = Operations.Fillet(box, box.Edges().Where(e => e.Center().Z > 4.9 && e.Center().X > 9.9), 2).Value;
        var f = rounded.Faces().Single(x => x.ToSurface().Value.TryGetCylinder(out _));
        var top = rounded.Faces().Single(x => Math.Abs(x.Center().Z - 5) < 1e-9);
        var side = rounded.Faces().Single(x => Math.Abs(x.Center().X - 10) < 1e-9);
        Say("modelled fillet against the top", SectionCurve.Make(f, top));
        Say("modelled fillet against the side", SectionCurve.Make(f, side));
    }
}
