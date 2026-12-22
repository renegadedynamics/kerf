// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// An offset surface's derivative of any order is its own (decision 82805; GitHub issue 107): with more orders in u than in
/// v it was its basis's, part or all of the offset's share left out. Each order is held to central differences of the order
/// below it, down to the point, and to the same order as <c>Derivatives</c> gives it.
/// </summary>
public class OffsetSurfaceDerivativeTests
{
    private static readonly CoordinateSystem Leaning = new(new Point3D(1, 2, 3), new Direction3D(1, 2, 2), new Direction3D(2, -1, 0));

    private static Curve3D Wave() => BSplineCurve3D.Interpolate([new Point3D(3, 0, 0), new Point3D(4, 0, 1), new Point3D(3, 0, 3), new Point3D(5, 0, 4)]).Value;

    private static BezierSurface Patch(bool pinched)
    {
        var poles = new Point3D[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                poles[(4 * i) + j] = pinched && j == 0 ? new Point3D(4.5, 0, 0) : new Point3D(3 * i, 3 * j, Math.Sin(1.3 * i) + (0.4 * i * j) - (0.1 * j * j));
            }
        }

        return new BezierSurface(new Grid<Point3D>(poles, 4, 4));
    }

    public static TheoryData<string> Names => [.. Surfaces.Keys];

    private static readonly Dictionary<string, (Func<Surface> Basis, double U, double V)> Surfaces = new()
    {
        ["extruded circle"] = (() => new ExtrusionSurface(new CircleCurve3D(Frame3D.XY, 4), new Direction3D(0, 0, 1)), 0.5, 0.5),
        ["extruded circle, leaning"] = (() => new ExtrusionSurface(new CircleCurve3D(Frame3D.XY, 4), new Direction3D(0, 1, 2)), 0.5, 0.5),
        ["extruded spline"] = (() => new ExtrusionSurface(Wave(), new Direction3D(0.2, 1, 0)), 1.1, 0.5),
        ["revolved spline"] = (() => new RevolutionSurface(Wave(), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0.7, 1.3),
        ["cylinder"] = (() => new CylindricalSurface(Leaning, 4), 0.5, 0.5),
        ["cone"] = (() => new ConicalSurface(Leaning, 0.4, 4), 0.5, 0.5),
        ["sphere"] = (() => new SphericalSurface(Leaning, 4), 0.5, 0.5),
        ["torus"] = (() => new ToroidalSurface(Leaning, 9, 3), 0.5, 0.5),
        ["plane"] = (() => new PlaneSurface(Leaning), 0.5, 0.5),
        ["patch"] = (() => Patch(false), 0.4, 0.3),
        ["offset patch"] = (() => new OffsetSurface(Patch(false), 0.3), 0.4, 0.3),
        ["trimmed patch"] = (() => new TrimmedSurface(Patch(false), 0.1, 0.9, 0.1, 0.9), 0.4, 0.3),
    };

    // The central difference of the order below, fourth order in its step
    private static Vector3D Difference(Func<double, Vector3D> f, double h) => ((f(h) - f(-h)) * 8 - (f(2 * h) - f(-2 * h))) / (12 * h);

    private static void Holds(Func<double, double, int, int, Vector3D> derivative, Func<double, double, Vector3D> point, double u, double v, string what)
    {
        Vector3D At(double a, double b, int i, int j) => i + j == 0 ? point(a, b) : derivative(a, b, i, j);
        for (int i = 0; i <= 3; i++)
        {
            for (int j = 0; j <= 3; j++)
            {
                if (i + j is 0 or > 4)
                {
                    continue;
                }

                Vector3D given = derivative(u, v, i, j);
                double allowed = 1e-6 * (1 + given.Magnitude);
                if (i > 0)
                {
                    Vector3D d = Difference(h => At(u + h, v, i - 1, j), 1e-3);
                    Assert.True((d - given).Magnitude < allowed, $"{what}, order ({i}, {j}): {given}, by differences in u {d}");
                }

                if (j > 0)
                {
                    Vector3D d = Difference(h => At(u, v + h, i, j - 1), 1e-3);
                    Assert.True((d - given).Magnitude < allowed, $"{what}, order ({i}, {j}): {given}, by differences in v {d}");
                }
            }
        }
    }

    [Fact]
    public void The_offset_of_an_extruded_circle_has_the_larger_circles_derivative()
    {
        // GitHub issue 107: (-1.9177, 3.5103), the radius 4 cylinder's
        var offset = new OffsetSurface(new ExtrusionSurface(new CircleCurve3D(Frame3D.XY, 4), new Direction3D(0, 0, 1)), 5);
        Vector3D d = offset.Derivative(0.5, 0.5, 1, 0);
        Assert.True((d - new Vector3D(-9 * Math.Sin(0.5), 9 * Math.Cos(0.5), 0)).Magnitude < 1e-12, $"{d}");
        Assert.True((offset.Derivative(0.5, 0.5, 2, 0) - new Vector3D(-9 * Math.Cos(0.5), -9 * Math.Sin(0.5), 0)).Magnitude < 1e-12);
    }

    [Theory]
    [MemberData(nameof(Names))]
    public void Every_order_is_the_surfaces_own(string name)
    {
        var (basis, u, v) = Surfaces[name];
        foreach (double by in new[] { 0.7, -0.7, 5.0 })
        {
            var offset = new OffsetSurface(basis(), by);
            Holds(offset.Derivative, (a, b) => offset.Evaluate(a, b) - default(Point3D), u, v, $"{name} offset {by}");
            var adaptor = new SurfaceAdaptor(offset);
            Holds(adaptor.EvalDN, (a, b) => adaptor.Value(a, b) - default(Point3D), u, v, $"{name} offset {by}, by its adaptor");

            var all = offset.EvalD3(u, v);
            (Vector3D Given, int I, int J)[] same =
            [
                (all.D1U, 1, 0), (all.D1V, 0, 1), (all.D2U, 2, 0), (all.D2V, 0, 2), (all.D2UV, 1, 1),
                (all.D3U, 3, 0), (all.D3V, 0, 3), (all.D3UUV, 2, 1), (all.D3UVV, 1, 2),
            ];
            foreach (var (given, i, j) in same)
            {
                Vector3D d = offset.Derivative(u, v, i, j);
                Assert.True((d - given).Magnitude < 1e-9 * (1 + given.Magnitude), $"{name} offset {by}, order ({i}, {j}): {d}, by EvalD3 {given}");
            }
        }
    }

    // Where the basis's normal is read from higher derivatives: a pinched side, and a line of zero speed (decision 3080)
    [Fact]
    public void Orders_agree_with_each_other_at_singular_points()
    {
        var hyperbola = new HyperbolaCurve3D(new Frame3D(new Point3D(12, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2, 1);
        var sheet = new ExtrusionSurface(new OffsetCurve3D(hyperbola, -0.5, new Direction3D(0, 1, 0)), new Direction3D(0, 0.3, 1));
        (OffsetSurface Surface, double U, double V, string What)[] at =
        [
            (new OffsetSurface(Patch(true), 0.3), 0.4, 0, "pinched side"),
            (new OffsetSurface(new SphericalSurface(Leaning, 4), 0.5), 0.5, Math.PI / 2, "pole"),
            (new OffsetSurface(sheet, -0.2), 1e-7, 0, "line of zero speed"),
        ];
        foreach (var (surface, u, v, what) in at)
        {
            var first = surface.EvalD1(u, v);
            Assert.True((surface.Derivative(u, v, 1, 0) - first.D1U).Magnitude < 1e-6 * (1 + first.D1U.Magnitude), $"{what}: {surface.Derivative(u, v, 1, 0)}, by EvalD1 {first.D1U}");
            Assert.True((surface.Derivative(u, v, 0, 1) - first.D1V).Magnitude < 1e-6 * (1 + first.D1V.Magnitude), $"{what}: {surface.Derivative(u, v, 0, 1)}, by EvalD1 {first.D1V}");
        }
    }

    // The same surface with u and v exchanged and the offset turned round has the same derivatives, by the orders OCCT always
    // got right (more in v than in u). At random points, and at those of a side drawn to a point
    [Fact]
    public void Orders_agree_with_the_surface_with_u_and_v_exchanged()
    {
        var random = new Random(107);
        var bad = new List<string>();
        int held = 0;
        for (int n = 0; n < 200; n++)
        {
            int nu = random.Next(3, 6), nv = random.Next(3, 6), side = n % 5;
            var poles = new Point3D[nu * nv];
            var tip = new Point3D(random.NextDouble(), random.NextDouble(), random.NextDouble());
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < nv; j++)
                {
                    bool pinched = (side is 1 && j == 0) || (side is 2 && j == nv - 1) || (side is 3 && i == 0) || (side is 4 && i == nu - 1);
                    poles[(i * nv) + j] = pinched ? tip : new Point3D((3 * i) + random.NextDouble(), (3 * j) + random.NextDouble(), 2 * random.NextDouble());
                }
            }

            double by = (0.1 + random.NextDouble()) * (n % 2 == 0 ? 1 : -1);
            var basis = new BezierSurface(new Grid<Point3D>(poles, nu, nv));
            var surface = new OffsetSurface(basis, by);
            var exchanged = new OffsetSurface(basis.SwappedUV(), -by);
            double a = 0.1 + (0.8 * random.NextDouble()), b = 0.1 + (0.8 * random.NextDouble());
            foreach (var (u, v) in new[] { (a, b), side switch { 1 => (a, 0.0), 2 => (a, 1.0), 3 => (0.0, b), 4 => (1.0, b), _ => (b, a) } })
            {
                foreach (var (i, j) in new[] { (1, 0), (2, 0), (3, 0), (2, 1), (3, 1), (3, 2) })
                {
                    Vector3D d = surface.Derivative(u, v, i, j), other = exchanged.Derivative(v, u, j, i);
                    held++;
                    if (!((d - other).Magnitude <= 1e-8 * (1 + other.Magnitude)))
                    {
                        bad.Add($"{n} side {side} ({u}, {v}) order ({i}, {j}): {d}, exchanged {other}");
                    }
                }
            }
        }

        Assert.True(bad.Count == 0, $"{bad.Count} of {held}\n{string.Join("\n", bad.Take(20))}");
    }
}
