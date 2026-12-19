// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Exchange.Step.Export.Geometry;
using Kerf.Engine.Exchange.Step.Geometry;
using Kerf.Engine.Collections;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Custom;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using StepToGeom = Kerf.Engine.Exchange.Step.Import.Geometry.StepToGeom;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// A closed B-spline written to STEP and read back is the same curve (lane STX). The reader makes a closed curve
/// periodic, as OCCT's does (CAX-IF TRJ4), by dropping its last pole; a clamped rational curve whose end weights
/// differ (a loft joined round its loop: weights 1 to 3.06 along the joined edge) then became another curve, and a
/// joined loft read back another solid, 6583.89 for 6470.58, valid and unsaid. Now the curve is made periodic only
/// where its periodic form is the same curve.
/// </summary>
public class ClosedSplineRoundTripTests
{
    private static Shape Fixture(string name)
    {
        using Stream stream = typeof(ClosedSplineRoundTripTests).Assembly.GetManifestResourceStream($"STEPControl.Issues.{name}.brep")!;
        Result<Shape> read = Brep.Read(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        return read.Value;
    }

    private static Shape ThroughStep(Shape shape)
    {
        using var stream = new MemoryStream();
        Result written = Step.Write(shape, stream);
        Assert.True(written.IsSuccess, written.Error?.Message);
        stream.Position = 0;
        Result<ModelNode> read = Step.Read(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        return read.Value.ToShape().Value;
    }

    private static double Volume(Shape shape) => shape.AllSolids().Sum(s => s.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value);

    private static double Area(Shape shape) => shape.IntegrateArea(new MassOptions { Tolerance = 1e-9 }).Value;

    // ---- the lofts of lane THK, joined round their loops into one closed rational face and split into faces

    [Theory]
    [InlineData("loft-ellipse-square-ends")]
    [InlineData("loft-seven-ellipses")]
    [InlineData("loft-seven-ellipses-square")]
    public void A_joined_loft_reads_back_from_STEP_as_the_same_solid(string name)
    {
        Shape joined = Fixture(name + "-joined");
        Shape split = Fixture(name + "-split");
        double volume = Volume(joined);
        double area = Area(joined);
        // the joined loft is the split one's solid: the measure is independent of how its side is cut into faces
        Assert.Equal(Volume(split), volume, 1e-7 * volume);
        Assert.Equal(Area(split), area, 1e-7 * area);

        foreach (Shape shape in new[] { joined, split })
        {
            Shape read = ThroughStep(shape);
            Assert.True(new Analyzer(read).IsValid());
            Assert.Equal(volume, Volume(read), 1e-7 * volume);
            Assert.Equal(area, Area(read), 1e-7 * area);
        }
    }

    [Fact]
    public void The_ellipse_with_square_ends_is_its_measured_volume()
    {
        // lane THK's figure for the loft, which a read made 6583.89
        Assert.Equal(6470.58, Volume(ThroughStep(Fixture("loft-ellipse-square-ends-joined"))), 0.005);
    }

    [Theory]
    [InlineData("loft-ellipse-square-ends")]
    [InlineData("loft-seven-ellipses")]
    public void A_joined_loft_cut_in_two_and_fused_again_is_never_another_solid(string name)
    {
        // the fuse unifies the two halves of the side face, on one surface, across the seam; making that surface
        // periodic dropped its last row of poles, weighted 3.06 where the first is 1, and the fuse was another valid
        // solid (6583.89 for 6470.58). The surface is no longer made periodic; the face unified without it isn't
        // valid, so the simplified fuse is refused, loud (a known limit), and the fuse unsimplified is the loft.
        Shape loft = Fixture(name + "-joined");
        double volume = Volume(loft);
        Shape box = Solid.Box(100, 100, 100, new Frame3D(new Point3D(-100, -50, -10), Direction3D.D.Z)).Value.Shape;
        var apart = new BooleanOptions { Simplify = false };
        Shape a = BooleanOperations.Cut([loft], [box], apart).Value.Shape;
        Shape b = BooleanOperations.Intersect([loft], [box], apart).Value.Shape;
        Result<ShapeWithHistory<Shape>> fused = BooleanOperations.Fuse([a], [b]);
        if (fused.IsSuccess)
        {
            Assert.True(new Analyzer(fused.Value.Shape).IsValid());
            Assert.Equal(volume, Volume(fused.Value.Shape), 1e-7 * volume);
        }
        else
        {
            Assert.Contains("isn't valid", fused.Error!.Message);
        }

        Result<ShapeWithHistory<Shape>> unsimplified = BooleanOperations.Fuse([a], [b], apart);
        Assert.True(unsimplified.IsSuccess, unsimplified.Error?.Message);
        Assert.True(new Analyzer(unsimplified.Value.Shape).IsValid());
        Assert.Equal(volume, Volume(unsimplified.Value.Shape), 1e-7 * volume);
    }

    // ---- curves converted to STEP entities and back

    private static NCollection_Array1<T> Array<T>(params T[] values) => NCollection_Array1<T>.From(values);

    // A closed loop, degree 2, clamped: its first and last poles meet
    private static readonly Point3D[] LoopPoles =
        [new(0, 0, 0), new(2, 0, 0), new(2, 2, 1), new(0, 2, 0), new(-1, 1, 0), new(0, 0, 0)];

    private static BSplineCurve3D ClampedLoop(double[] weights) =>
        new(Array(LoopPoles), Array(weights), Array(0.0, 1.0, 2.0, 3.0, 4.0), Array(3, 1, 1, 1, 3), 2, false);

    private static BSplineCurve3D ThroughStep(BSplineCurve3D curve)
    {
        StepBSplineCurveWithKnotsAndRationalBSplineCurve written = new MakeBSplineCurveWithKnotsAndRationalBSplineCurve(curve).Value();
        return StepToGeom.MakeBSplineCurve(written)!;
    }

    private static BSplineCurve2D ThroughStep(BSplineCurve2D curve)
    {
        StepBSplineCurveWithKnotsAndRationalBSplineCurve written = new MakeBSplineCurveWithKnotsAndRationalBSplineCurve(curve).Value();
        return StepToGeom.MakeBSplineCurve2d(written)!;
    }

    // The largest distance between the two curves over the first's range, at 64 parameters a span
    private static double Distance(Curve3D a, Curve3D b)
    {
        double most = 0;
        for (int i = 0; i <= 640; i++)
        {
            double u = a.FirstParameter + (a.LastParameter - a.FirstParameter) * i / 640.0;
            most = Math.Max(most, a.Value(u).DistanceTo(b.Value(u)));
        }
        return most;
    }

    private static double Distance(Curve2D a, Curve2D b)
    {
        double most = 0;
        for (int i = 0; i <= 640; i++)
        {
            double u = a.FirstParameter + (a.LastParameter - a.FirstParameter) * i / 640.0;
            most = Math.Max(most, a.Value(u).DistanceTo(b.Value(u)));
        }
        return most;
    }

    [Fact]
    public void A_closed_rational_curve_whose_end_weights_differ_stays_clamped()
    {
        BSplineCurve3D curve = ClampedLoop([1, 2, 1, 2, 1, 3]);
        Assert.True(curve.IsClosed);
        // the periodic form OCCT makes (its last pole and weight dropped) is another curve
        Assert.True(Distance(curve, curve.WithPeriodic()) > 0.1);

        BSplineCurve3D read = ThroughStep(curve);
        Assert.False(read.IsPeriodic);
        Assert.Equal(6, read.ControlPointCount);
        Assert.Equal(curve.Weights, read.Weights);
        Assert.True(Distance(curve, read) < 1e-15);
    }

    [Fact]
    public void A_closed_rational_curve_whose_end_weights_agree_is_still_made_periodic()
    {
        BSplineCurve3D curve = ClampedLoop([1, 2, 1, 2, 1, 1]);
        BSplineCurve3D read = ThroughStep(curve);
        Assert.True(read.IsPeriodic);
        Assert.Equal(5, read.ControlPointCount);
        Assert.True(Distance(curve, read) < 1e-14);
    }

    [Fact]
    public void A_circle_as_a_clamped_rational_spline_is_still_made_periodic()
    {
        // the circle of radius 2 as nine poles (weights 1 and √2/2), clamped: closed, its end weights both 1
        double h = Math.Sqrt(0.5);
        Point3D[] poles = [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0), new(-2, 2, 0), new(-2, 0, 0), new(-2, -2, 0), new(0, -2, 0), new(2, -2, 0), new(2, 0, 0)];
        var circle = new BSplineCurve3D(Array(poles), Array(1, h, 1, h, 1, h, 1, h, 1), Array(0.0, 1, 2, 3, 4), Array(3, 2, 2, 2, 3), 2, false);
        BSplineCurve3D read = ThroughStep(circle);
        Assert.True(read.IsPeriodic);
        Assert.Equal(8, read.ControlPointCount);
        for (int i = 0; i <= 400; i++)
        {
            double u = 4.0 * i / 400;
            Assert.Equal(2.0, read.Value(u).DistanceTo(new Point3D(0, 0, 0)), 1e-14);
        }
        Assert.True(Distance(circle, read) < 1e-14);
    }

    [Fact]
    public void A_periodic_spline_round_trips_periodic()
    {
        Point3D[] poles = [new(0, 0, 0), new(3, 0, 1), new(4, 3, 0), new(1, 4, -1), new(-2, 2, 0)];
        var plain = new BSplineCurve3D(Array(poles), Array(0.0, 1, 2, 3, 4, 5), Array(1, 1, 1, 1, 1, 1), 3, true);
        var rational = new BSplineCurve3D(Array(poles), Array(1.0, 2, 0.5, 1.5, 3), Array(0.0, 1, 2, 3, 4, 5), Array(1, 1, 1, 1, 1, 1), 3, true);
        foreach (BSplineCurve3D curve in new[] { plain, rational })
        {
            BSplineCurve3D read = ThroughStep(curve);
            Assert.True(read.IsPeriodic);
            Assert.Equal(5, read.ControlPointCount);
            Assert.True(Distance(curve, read) < 1e-14);
        }
    }

    [Fact]
    public void A_closed_rational_curve_in_2D_whose_end_weights_differ_stays_clamped()
    {
        Point2D[] poles = [new(0, 0), new(2, 0), new(2, 2), new(0, 2), new(-1, 1), new(0, 0)];
        var curve = new BSplineCurve2D(Array(poles), Array(1.0, 2, 1, 2, 1, 3), Array(0.0, 1, 2, 3, 4), Array(3, 1, 1, 1, 3), 2, false);
        Assert.True(Distance(curve, curve.WithPeriodic()) > 0.1);

        BSplineCurve2D read = ThroughStep(curve);
        Assert.False(read.IsPeriodic);
        Assert.Equal(6, read.ControlPointCount);
        Assert.True(Distance(curve, read) < 1e-15);

        var agreeing = new BSplineCurve2D(Array(poles), Array(1.0, 2, 1, 2, 1, 1), Array(0.0, 1, 2, 3, 4), Array(3, 1, 1, 1, 3), 2, false);
        BSplineCurve2D periodic = ThroughStep(agreeing);
        Assert.True(periodic.IsPeriodic);
        Assert.True(Distance(agreeing, periodic) < 1e-14);
    }

    // ---- a surface closed in U whose end rows' weights are in another ratio

    [Fact]
    public void A_surface_closed_in_U_whose_end_weights_differ_reads_back_unchanged()
    {
        var poles = new NCollection_Array2<Point3D>(1, 6, 1, 2);
        var weights = new NCollection_Array2<double>(1, 6, 1, 2);
        double[] w = [1, 2, 1, 2, 1, 3];
        for (int i = 1; i <= 6; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                Point3D p = LoopPoles[i - 1];
                poles[i, j] = new Point3D(p.X, p.Y, p.Z + 5 * (j - 1));
                weights[i, j] = w[i - 1];
            }
        }
        var surface = new BSplineSurface(poles, weights, Array(0.0, 1.0, 2.0, 3.0, 4.0), Array(0.0, 1.0), Array(3, 1, 1, 1, 3), Array(2, 2), 2, 1);
        var written = new MakeBSplineSurfaceWithKnotsAndRationalBSplineSurface(surface).Value();
        BSplineSurface read = StepToGeom.MakeBSplineSurface(written)!;
        Assert.False(read.IsUPeriodic);
        Assert.Equal(6, read.UControlPointCount);
        double most = 0;
        for (int i = 0; i <= 120; i++)
        {
            for (int j = 0; j <= 4; j++)
            {
                most = Math.Max(most, surface.Value(4.0 * i / 120, j / 4.0).DistanceTo(read.Value(4.0 * i / 120, j / 4.0)));
            }
        }
        Assert.True(most < 1e-15);
    }

    // ---- ShapeCustom's ConvertToPeriodic, which the STEP read calls for every B-spline surface

    [Fact]
    public void A_surface_made_periodic_in_U_is_not_left_periodic_in_V_where_V_would_change_it()
    {
        // the reviewer's case: U clamped and closed with equal end weights (made periodic, the same surface); V
        // unclamped (knots of multiplicity 1) and closed, its last two rows the first two weighted 3. V was made periodic
        // in place on the U copy, so refusing it restored nothing: the result was 0.266 off
        double[] ux = [1, 1, -1, -1, 1, 1], uy = [0, 1, 1, -1, -1, 0];
        double[] r = [2, 3, 3, 2, 2, 3], z = [0, 0, 1, 1, 0, 0], a = [1, 1, 1, 1, 3, 3];
        var poles = new NCollection_Array2<Point3D>(1, 6, 1, 6);
        var weights = new NCollection_Array2<double>(1, 6, 1, 6);
        for (int i = 1; i <= 6; i++)
        {
            for (int j = 1; j <= 6; j++)
            {
                poles[i, j] = new Point3D(r[j - 1] * ux[i - 1], r[j - 1] * uy[i - 1], z[j - 1]);
                weights[i, j] = a[j - 1];
            }
        }
        var surface = new BSplineSurface(poles, weights, Array(0.0, 1, 2, 3, 4), Array(0.0, 1, 2, 3, 4, 5, 6, 7, 8),
                                         Array(3, 1, 1, 1, 3), Array(1, 1, 1, 1, 1, 1, 1, 1, 1), 2, 2);
        Surface? converted = new SurfaceCustom(surface).ConvertToPeriodic(false);
        Assert.NotNull(converted);
        Assert.True(converted.IsUPeriodic);
        Assert.False(converted.IsVPeriodic);
        Assert.True(MostApart(surface, converted) < 1e-14);
    }

    [Theory]
    [InlineData(50)]
    [InlineData(200)]
    public void A_large_closed_surface_is_still_made_periodic(int n)
    {
        // n by n poles, degree 3, clamped, closed in U with its end rows equal (weights too): periodic in U, the same
        // surface; only the patches next to the seam (and the middle) are compared, so this costs little (decision 95701)
        var poles = new NCollection_Array2<Point3D>(1, n, 1, n);
        var weights = new NCollection_Array2<double>(1, n, 1, n);
        for (int i = 1; i <= n; i++)
        {
            double t = 2 * Math.PI * (i - 1) / (n - 1);
            for (int j = 1; j <= n; j++)
            {
                double radius = 10 + Math.Sin(j * 0.3);
                poles[i, j] = new Point3D(radius * Math.Cos(t), radius * Math.Sin(t), j);
                weights[i, j] = 1 + 0.2 * Math.Sin(j * 0.7);
            }
        }
        var knots = new double[n - 2];
        var mults = new int[n - 2];
        for (int k = 0; k < n - 2; k++)
        {
            knots[k] = k;
            mults[k] = 1;
        }
        mults[0] = mults[n - 3] = 4;
        var surface = new BSplineSurface(poles, weights, Array(knots), Array(knots), Array(mults), Array(mults), 3, 3);
        Surface? converted = new SurfaceCustom(surface).ConvertToPeriodic(false);
        Assert.NotNull(converted);
        Assert.True(converted.IsUPeriodic);
        Assert.True(MostApart(surface, converted) < 1e-12);
    }

    private static double MostApart(Surface a, Surface b)
    {
        a.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        double most = 0;
        for (int i = 0; i <= 100; i++)
        {
            for (int j = 0; j <= 100; j++)
            {
                double u = u0 + (u1 - u0) * i / 100, v = v0 + (v1 - v0) * j / 100;
                most = Math.Max(most, a.Value(u, v).DistanceTo(b.Value(u, v)));
            }
        }
        return most;
    }

    // ---- the exact test for clamped ends against the sampled one (decision 95701)

    [Fact]
    public void The_exact_test_of_clamped_ends_agrees_with_the_sampled_test_on_random_curves_and_surfaces()
    {
        // random clamped closed curves and surfaces, degrees 1 to 9: end weights equal or not, the last pole (row) at
        // 0, 0.1 or 10 tolerances from the first; where the exact test decides, the sampled test decides the same
        const double tolerance = 1e-7;
        var random = new Random(95701);
        int decided = 0, refused = 0;
        for (int trial = 0; trial < 300; trial++)
        {
            int degree = 1 + random.Next(9);
            int n = degree + 2 + random.Next(6);
            double gap = new[] { 0.0, 0.1, 10.0 }[random.Next(3)] * tolerance;
            bool sameWeights = random.Next(3) > 0;
            BSplineCurve3D curve = RandomClampedLoop(random, degree, n, gap, sameWeights);
            BSplineCurve3D periodic = curve.WithPeriodic();
            bool exact = curve.SameOnceClampedEndsJoin(tolerance);
            bool sampled = curve.AgreesWithSampled(periodic, tolerance);
            Assert.Equal(sameWeights && gap <= tolerance, exact);
            if (sameWeights)
            {
                Assert.Equal(exact, sampled);
                Assert.Equal(sampled, curve.AgreesWith(periodic, tolerance));
                decided++;
            }
            else
            {
                Assert.False(sampled);
                refused++;
            }

            BSplineSurface surface = RandomClampedTube(random, degree, n, gap, sameWeights);
            BSplineSurface tube = surface.WithUPeriodic();
            bool exactSurface = surface.SameOnceClampedEndsJoin(true, tolerance);
            bool sampledSurface = surface.AgreesWith(tube, tolerance, sampledOnly: true);
            Assert.Equal(sameWeights && gap <= tolerance, exactSurface);
            Assert.Equal(sameWeights ? exactSurface : false, sampledSurface);
            Assert.Equal(sampledSurface, surface.AgreesWith(tube, tolerance));
        }
        Assert.True(decided > 100 && refused > 50);
    }

    private static double[] RandomWeights(Random random, int n, bool sameEnds)
    {
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            w[i] = 0.5 + 2.5 * random.NextDouble();
        }
        w[n - 1] = sameEnds ? w[0] : w[0] * (1.5 + random.NextDouble());
        return w;
    }

    private static (double[] Knots, int[] Mults) ClampedKnots(int degree, int n)
    {
        int count = n - degree + 1;
        var knots = new double[count];
        var mults = new int[count];
        for (int k = 0; k < count; k++)
        {
            knots[k] = k;
            mults[k] = 1;
        }
        mults[0] = mults[count - 1] = degree + 1;
        return (knots, mults);
    }

    private static Point3D LoopPoint(Random random, int i, int n, double z) =>
        new(10 * Math.Cos(2 * Math.PI * i / (n - 1)) + random.NextDouble(), 10 * Math.Sin(2 * Math.PI * i / (n - 1)) + random.NextDouble(), z);

    private static BSplineCurve3D RandomClampedLoop(Random random, int degree, int n, double gap, bool sameWeights)
    {
        var poles = new Point3D[n];
        for (int i = 0; i < n - 1; i++)
        {
            poles[i] = LoopPoint(random, i, n, random.NextDouble());
        }
        poles[n - 1] = new Point3D(poles[0].X + gap, poles[0].Y, poles[0].Z);
        (double[] knots, int[] mults) = ClampedKnots(degree, n);
        return new BSplineCurve3D(Array(poles), Array(RandomWeights(random, n, sameWeights)), Array(knots), Array(mults), degree, false);
    }

    private static BSplineSurface RandomClampedTube(Random random, int degree, int n, double gap, bool sameWeights)
    {
        var poles = new NCollection_Array2<Point3D>(1, n, 1, 3);
        var weights = new NCollection_Array2<double>(1, n, 1, 3);
        for (int j = 1; j <= 3; j++)
        {
            double[] w = RandomWeights(random, n, sameWeights);
            for (int i = 1; i < n; i++)
            {
                poles[i, j] = LoopPoint(random, i - 1, n, 4 * j);
                weights[i, j] = w[i - 1];
            }
            poles[n, j] = new Point3D(poles[1, j].X, poles[1, j].Y + gap, poles[1, j].Z);
            weights[n, j] = w[n - 1];
        }
        (double[] knots, int[] mults) = ClampedKnots(degree, n);
        return new BSplineSurface(poles, weights, Array(knots), Array(0.0, 1.0), Array(mults), Array(3, 3), degree, 2);
    }
}
