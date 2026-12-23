// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// An approximation the engine keeps further off than its tolerance, with no exact form to fall back on, is said by the
/// operation that made it: <c>geometry.conversion-inexact</c>, with <c>largest</c> and <c>tolerance</c> (decision 2793).
/// </summary>
public class InexactFitWarningTests
{
    private static (Wire Profile, Wire Spine) Bend()
    {
        Wire profile = Wire.FromEdges([Edge.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        Curve3D cubic = new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(0, 0, 15), new Point3D(15, 15, 15), new Point3D(15, 15, 0)]);
        return (profile, Wire.FromEdges([Edge.FromCurve(cubic).Value]).Value);
    }

    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-9)]
    public void A_sweep_within_its_tolerance_says_nothing_of_it(double tolerance)
    {
        // The swept surface is OCCT's approximation, kept whatever its error, which the sweep now says where it's past the
        // tolerance asked; this one comes within it, even at 1e-9 (3.7e-10)
        var (profile, spine) = Bend();
        Result<ShapeWithHistory<Shape>> swept = Sweeps.Sweep(profile, spine, new SweepOptions { Tolerance = tolerance });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == GeometryDiagnostics.ConversionInexact);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_spindle_torus_less_than_a_whole_turn_of_its_tube_is_written_to_STEP_on_its_surface(bool offset)
    {
        // The STEP writer turns a torus whose tube passes through its axis, or an offset of one, into a surface of
        // revolution of the tube's circle, converted to a B-spline where the face is less than a whole turn of the tube:
        // the review's case through ShapeConstruct's conversion (decision 2793). A circle's approximation is kept only
        // within its tolerance, and the circle converts exactly otherwise, so the surface read back is the face's, at the
        // same parameters, with nothing said. (The face's boundary read back isn't checked here: see decision 2793.)
        var torus = new ToroidalSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), 2, 3);
        Surface surface = offset ? new OffsetSurface(torus, 0.5) : torus;
        // The offset's piece stops short of the axis: across it, its STEP isn't read back (exchange.nothing-done), as a face's
        // wasn't. The shell here passed it with its two ends made one edge (decision 82901)
        double end = offset ? 1.5 : 2.5;
        var face = ShapeFactory.FromSurface(surface, (new Interval(0, Math.PI), new Interval(0.5, end))).Value;
        var stream = new MemoryStream();
        Result written = Step.Write(face, stream);
        Assert.True(written.IsSuccess, written.Error?.Message);
        Assert.Empty(written.Diagnostics);
        Face read = Assert.Single(Step.Read(new MemoryStream(stream.ToArray())).Value.ToShape().Value.AllFaces());
        Assert.True(read.TryGetSurface(out Surface? back));
        double worst = 0;
        for (int i = 0; i <= 10; i++)
        {
            for (int j = 0; j <= 10; j++)
            {
                double u = Math.PI * i / 10, v = 0.5 + (end - 0.5) * j / 10;
                worst = Math.Max(worst, surface.Evaluate(u, v).DistanceTo(back!.Evaluate(u, v)));
            }
        }

        Assert.True(worst < 1e-6, $"{worst} off");
    }
    // The reviews' narrow bump: a B-spline of the degree along x, `length` long, of 40 simple spans and five more crowded
    // by a parameter of 0.53, the pole whose Greville abscissa is nearest it raised by `height`
    private static BSplineCurve3D Bumped(int degree, double width, double length, double height)
    {
        var knots = Enumerable.Range(0, 41).Select(i => i / 40.0)
            .Concat([0.53 - width, 0.53 - width / 2, 0.53, 0.53 + width / 2, 0.53 + width]).Distinct().Order().ToList();
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == knots.Count - 1 ? degree + 1 : 1)];
        var flat = knots.SelectMany((k, i) => Enumerable.Repeat(k, mults[i])).ToList();
        int count = flat.Count - degree - 1;
        double[] greville = [.. Enumerable.Range(0, count).Select(i => Enumerable.Range(1, degree).Average(j => flat[i + j]))];
        int raised = Array.IndexOf(greville, greville.MinBy(g => Math.Abs(g - 0.53)));
        Point3D[] poles = [.. greville.Select((g, i) => new Point3D(length * g, i == raised ? height : 0, 0))];
        return new BSplineCurve3D(poles, [.. knots], mults, degree);
    }

    [Theory]
    [InlineData(3)]
    [InlineData(5)]
    public void Healing_that_loses_a_narrow_bump_says_so(int degree)
    {
        // The reviews of f7c483590 and 00656e80d: an edge 10 long with a bump 0.1 high, approximated at 0.01 in at most four
        // segments, lost its bump silently, at degree 3 and then, past the sampled measure's breaks, at degree 5. Its
        // approximation's deviation is now proved, and the result warns with how far it may be off
        Edge edge = ShapeFactory.FromCurve(Bumped(degree, 0.002, 10, 0.1)).Value;
        Result<ShapeWithHistory<Shape>> healed = Kerf.Healing.HealingOperations.ApproximateBSplines(edge,
            new Kerf.Healing.BSplineApproximationOptions { Tolerance3D = 0.01, MaxSegments = 4, MaxDegree = 9, CheckResult = false });
        Assert.True(healed.IsSuccess, healed.Error?.Message);
        Diagnostic warning = Assert.Single(healed.Diagnostics, d => d.Code == GeometryDiagnostics.ConversionInexact);
        Assert.True(warning.TryGetValue("largest", out double largest) && largest > 0.05);
    }
}
