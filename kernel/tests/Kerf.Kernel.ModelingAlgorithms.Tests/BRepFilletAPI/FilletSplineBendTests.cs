// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Features.Api;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Fillets past a bend on a B-spline or Bézier outline (decisions 56101 to 56104; review 1's finding 3 of lane U4): the tightest
/// curvature found where it can't be missed, the radius past it refused, and below it the fillet right by Pappus. Every
/// expected limit is the outline's least radius of curvature found apart from the code under test, by sampling a million
/// points and refining the least by golden section.
/// </summary>
public class FilletSplineBendTests
{
    // A 40 by 30 rounded rectangle whose corners are cubic Béziers from one side to the next round a corner centre, their handles
    // h times the corner's size: short handles make the corner tightest at its ends, where it meets the sides (0.964 for
    // 5 and 0.3), which no sample at the joint between straight and curved could tell from the side's own straightness
    private static (Shape Prism, Edge Seed, BezierCurve3D[] Corners) Plate(double rho, double h)
    {
        const double x = 20, y = 15, height = 20;
        var wire = new MakeWire();
        var corners = new List<BezierCurve3D>();
        (double Cx, double Cy, double A)[] centres = [(x - rho, -y + rho, -90), (x - rho, y - rho, 0), (-x + rho, y - rho, 90), (-x + rho, -y + rho, 180)];
        Point3D? previous = null;
        Point3D? start = null;
        foreach ((double cx, double cy, double a) in centres)
        {
            double a0 = a * Math.PI / 180, a1 = a0 + Math.PI / 2;
            Point3D p0 = new(cx + rho * Math.Cos(a0), cy + rho * Math.Sin(a0), 0), p3 = new(cx + rho * Math.Cos(a1), cy + rho * Math.Sin(a1), 0);
            Point3D p1 = new(p0.X - h * rho * Math.Sin(a0), p0.Y + h * rho * Math.Cos(a0), 0);
            Point3D p2 = new(p3.X + h * rho * Math.Sin(a1), p3.Y - h * rho * Math.Cos(a1), 0);
            if (previous is { } from)
            {
                wire.Add(new MakeEdge(from, p0).Edge());
            }
            start ??= p0;
            var bezier = new BezierCurve3D([p0, p1, p2, p3]);
            corners.Add(bezier);
            wire.Add(new MakeEdge(bezier).Edge());
            previous = p3;
        }
        wire.Add(new MakeEdge(previous!.Value, start!.Value).Edge());
        Face face = new MakeFace(wire.Wire()).Face();
        Shape prism = new ApiMakePrism(face, new Vector3D(0, 0, height), true).Shape();
        Edge seed = prism.AllEdges().First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Line && e.AllVertices().All(v => Math.Abs(v.Point.Z - height) < 1e-9));
        return (prism, seed, [.. corners]);
    }

    // The least radius of curvature of the corners, by a million samples and golden section about the least
    private static double SampledLeast(IEnumerable<BezierCurve3D> corners)
    {
        double least = double.MaxValue;
        foreach (BezierCurve3D bezier in corners)
        {
            double Radius(double t)
            {
                var c = new EdgeCurveAdaptor(new MakeEdge(bezier).Edge());
                c.D2(t, out _, out Vector3D d1, out Vector3D d2);
                return Math.Pow(d1.Magnitude, 3) / Math.Abs(d1.Cross(d2).Z);
            }
            var curve = new EdgeCurveAdaptor(new MakeEdge(bezier).Edge());
            const int n = 250_000;
            int best = 0;
            double bestValue = double.MaxValue;
            for (int i = 0; i <= n; i++)
            {
                curve.D2((double)i / n, out _, out Vector3D d1, out Vector3D d2);
                double r = Math.Pow(d1.Magnitude, 3) / Math.Abs(d1.Cross(d2).Z);
                if (r < bestValue)
                {
                    (bestValue, best) = (r, i);
                }
            }
            double a = Math.Max(0, (best - 1.0) / n), b = Math.Min(1, (best + 1.0) / n);
            for (int k = 0; k < 100; k++)
            {
                double c1 = b - 0.618033988749895 * (b - a), c2 = a + 0.618033988749895 * (b - a);
                if (Radius(c1) < Radius(c2))
                {
                    b = c2;
                }
                else
                {
                    a = c1;
                }
            }
            least = Math.Min(least, Math.Min(bestValue, Radius(0.5 * (a + b))));
        }
        return least;
    }

    // The top loop filleted r, by Pappus: the section r²(1 - π/4) swept round the outline, its centroid r(10 - 3π)/(12 - 3π) in
    // from it, on a convex outline turning 2π, along the perimeter less 2π times that (while r is under the least radius)
    private static double Pappus(Shape prism, double r)
    {
        double perimeter = prism.AllFaces().First(f => f.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-9)).IntegrateLength().Value;
        double section = r * r * (1 - Math.PI / 4), centroid = r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
        return prism.IntegrateVolume().Value - section * (perimeter - 2 * Math.PI * centroid);
    }

    [Theory]
    [InlineData(5.0, 0.3)]
    [InlineData(5.0, 0.45)]
    [InlineData(8.0, 0.2)]
    public void The_limit_is_the_outlines_least_radius_of_curvature(double rho, double h)
    {
        (Shape prism, Edge seed, BezierCurve3D[] corners) = Plate(rho, h);
        double least = SampledLeast(corners);
        SizeBound limit = prism.FilletRadiusBound([seed]).Value!.Value;
        // Said to nine places rounded down; the sampled least is never below the true least
        Assert.InRange(limit.Value, least - 2e-9, least + 1e-12);
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(0.9)]
    [InlineData(0.999)]
    [InlineData(1.0)]
    public void Below_and_at_the_least_radius_the_top_loop_is_right_by_pappus(double share)
    {
        (Shape prism, Edge seed, BezierCurve3D[] corners) = Plate(5, 0.3);
        double r = share * prism.FilletRadiusBound([seed]).Value!.Value.Value;
        Result<ShapeWithHistory<Shape>> made = prism.Fillet([seed], r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Pappus(prism, r), made.Value.Shape.IntegrateVolume().Value, 1e-4);
        _ = corners;
    }

    [Theory]
    [InlineData(1.0001)]
    [InlineData(1.01)]
    [InlineData(1.1)]
    [InlineData(2.0)]
    public void Past_the_least_radius_the_fillet_is_refused_saying_the_most_that_fits(double share)
    {
        // OCCT built such fillets valid and low (review 1: 0.80 to 13.4 mm³ on five-point splines), each try taking seconds
        (Shape prism, Edge seed, _) = Plate(5, 0.3);
        double limit = prism.FilletRadiusBound([seed]).Value!.Value.Value;
        Result<ShapeWithHistory<Shape>> made = prism.Fillet([seed], share * limit);
        Assert.True(made.IsFailure);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(limit, most, 1e-12);
        Assert.Contains("tightest curvature of a convex curve", made.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_sharp_peak_between_samples_is_found()
    {
        // A hairpin: right along the x axis, a tight turn, and back a little higher. Its curvature peaks in a narrow window off any
        // regular grid: 65 samples see a fraction of it; the Bernstein roots find it to the last digits
        var bezier = new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(9, 0.02, 0), new Point3D(0, 0.03, 0)]);
        var curve = new EdgeCurveAdaptor(new MakeEdge(bezier).Edge());
        List<PlanarCurvature.Peak> peaks = PlanarCurvature.Peaks(curve, 0, 1, Direction3D.UnitZ)!;
        double found = peaks.Max(static p => p.Curvature);
        double reference = 1 / SampledLeast([bezier]);
        Assert.Equal(reference, found, reference * 1e-9);

        double sampled = 0;
        for (int i = 0; i <= 64; i++)
        {
            curve.D2(i / 64.0, out _, out Vector3D d1, out Vector3D d2);
            sampled = Math.Max(sampled, d1.Cross(d2).Z / Math.Pow(d1.Magnitude, 3));
        }
        Assert.True(sampled < 0.5 * found, $"65 samples found {sampled} of {found}");
    }

    [Fact]
    public void A_rational_arc_of_a_circle_has_its_circles_curvature()
    {
        // A quarter circle of radius 3 as a rational quadratic: the numerator of dκ/dt is zero throughout, and any point stands for it
        double w = Math.Sqrt(0.5);
        var arc = new BezierCurve3D([new Point3D(3, 0, 0), new Point3D(3, 3, 0), new Point3D(0, 3, 0)], [1, w, 1]);
        List<PlanarCurvature.Peak> peaks = PlanarCurvature.Peaks(new EdgeCurveAdaptor(new MakeEdge(arc).Edge()), 0, 1, Direction3D.UnitZ)!;
        Assert.NotEmpty(peaks);
        Assert.All(peaks, static p => Assert.Equal(1 / 3.0, p.Curvature, 1e-12));
        // Seen from below, it bends the other way: nothing towards that side
        Assert.Empty(PlanarCurvature.Peaks(new EdgeCurveAdaptor(new MakeEdge(arc).Edge()), 0, 1, Direction3D.UnitZ.Reversed())!);
    }

    [Fact]
    public void A_plate_with_bezier_corners_takes_a_fillet_within_them_on_every_edge()
    {
        // No false refusal: every edge of the plate at half its least radius (0.964); at 1, past it, the top and bottom loops
        // are refused, as they should be
        (Shape prism, Edge seed, _) = Plate(5, 0.3);
        double least = prism.FilletRadiusBound([seed]).Value!.Value.Value;
        Assert.Equal(0.964285714, least, 1e-9);
        Result<ShapeWithHistory<Shape>> made = prism.Fillet(prism.AllEdges(), 0.5);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(FilletDiagnostics.TooLarge, prism.Fillet(prism.AllEdges(), 1).Error!.Code);
    }

    [Theory]
    [InlineData(5)]
    [InlineData(12)]
    public void A_cylinder_cut_on_a_slant_takes_a_ball_of_its_own_radius_and_no_more(double degrees)
    {
        // FilletSphereTests' tilted foot: a block's upright edges rounded 3, its foot cut on a slope, so each corner of the foot is
        // an ellipse beside a cylinder whose axis isn't square to it. The ball's contact is judged on the cylinder (decision
        // 56103), whose curvature is 1/3 everywhere: the limit is 3 exactly, the sphere corner, which builds. The first form of
        // the judge stopped its search at its first guess, ρ/k (2.376 at 12°), and refused it
        const double r = 3, w = 40, d = 30, h = 20;
        double beta = degrees * Math.PI / 180;
        Shape block = Solid.Box(w, d, h).Value.Shape;
        Shape rounded = block.Fillet(block.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[^1].Point.Z) > 1e-9), r).Value.Shape;
        var up = new Vector3D(0, -Math.Sin(beta), Math.Cos(beta));
        var along = new Vector3D(0, Math.Cos(beta), Math.Sin(beta));
        var through = new Point3D(w / 2, d / 2, 4);
        Point3D origin = through.Translated(up * -50 + new Vector3D(-w, 0, 0) + along * -d * 2);
        Shape tool = Solid.Box(3 * w, 4 * d, 50, new Frame3D(origin, new Direction3D(up.X, up.Y, up.Z), new Direction3D(1, 0, 0))).Value.Shape;
        Shape tilted = rounded.Cut(tool).Value.Shape;
        Edge foot = tilted.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.X) < 1e-9) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Line
            && e.AllVertices().All(v => Math.Abs((v.Point.X - through.X) * up.X + (v.Point.Y - through.Y) * up.Y + (v.Point.Z - through.Z) * up.Z) < 1e-9));

        Assert.Equal(r, tilted.FilletRadiusBound([foot]).Value!.Value.Value, 1e-12);
        Assert.True(tilted.Fillet([foot], r).IsSuccess);
        Result<ShapeWithHistory<Shape>> past = tilted.Fillet([foot], r + 0.01);
        Assert.Equal(FilletDiagnostics.TooLarge, past.Error!.Code);
        Assert.True(past.Error.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(r, most, 1e-12);
    }

    [Theory]
    [InlineData(new double[] { 1, 1e4, 1, 1, 1e-4, 1 })]
    [InlineData(new double[] { 1, 1e-6, 1e6, 1, 1, 1 })]
    public void A_rational_arcs_ends_are_read_by_the_end_formula_however_extreme_its_weights(double[] weights)
    {
        // Review 1: weights with a range of 1e8 made the speed at an end look vanishing against the largest coefficient, and the
        // curvature was read from inside, 12,000 times looser. At an end of degree n it's ((n−1)/n)·(w₀w₂/w₁²)·|ΔP₀ × ΔP₁|/|ΔP₀|³
        Point3D[] poles = [new(-10, 0, 0), new(-8, 8, 0), new(-2, 12, 0), new(2, 12, 0), new(8, 8, 0), new(10, 0, 0)];
        var arc = new BezierCurve3D(poles, weights);
        double End(int i0, int i1, int i2)
        {
            Vector3D a = new(poles[i0], poles[i1]), b = new(poles[i1], poles[i2]);
            return 0.8 * weights[i0] * weights[i2] / (weights[i1] * weights[i1]) * Math.Abs(a.Cross(b).Z) / Math.Pow(a.Magnitude, 3);
        }
        double expected = Math.Max(End(0, 1, 2), End(5, 4, 3));
        // The arc turns clockwise seen from +z: towards the side seen from -z
        List<PlanarCurvature.Peak> peaks = PlanarCurvature.Peaks(new EdgeCurveAdaptor(new MakeEdge(arc).Edge()), 0, 1, Direction3D.UnitZ.Reversed())!;
        Assert.Equal(expected, peaks.Max(static p => p.Curvature), expected * 1e-9);
    }
}
