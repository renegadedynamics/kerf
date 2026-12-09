// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// Decision 2681 (K-40b's check, decision 2977, brought to the other readers): a grid evaluator gives an empty grid where a
/// point can't be evaluated, and a reader that read it indexed past it (an index fault, the kernel's bug code) or, where
/// it iterated, read nothing as data. Each reader now refuses with an undefined value, as a point that can't be evaluated
/// is. The surface is <see cref="Extrema_SurfacePSTests.GenExtPS_refuses_a_grid_it_cant_evaluate"/>'s: a revolution of an
/// offset of a curve that stands still over its first span, whose normal isn't defined over that whole band, so every
/// grid over its range meets it.
/// </summary>
public class EmptyGridTests
{
    // A cubic B-spline whose first four poles are one point: C2, but of zero speed over its first span
    private static BSplineCurve3D Still() =>
        new([new Point3D(0, 0, 0), new Point3D(0, 0, 0), new Point3D(0, 0, 0), new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(2, 0, 0)],
            [0, 1, 2, 3], [4, 1, 1, 4], 3);

    internal static RevolutionSurface StillSurface() =>
        new(new OffsetCurve3D(Still(), 0.1, new Direction3D(0, 1, 0)), new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1)));

    private static NCollection_Array1<double> Params(params double[] values)
    {
        var array = new NCollection_Array1<double>(1, values.Length);
        for (int i = 0; i < values.Length; i++)
        {
            array[i + 1] = values[i];
        }

        return array;
    }

    private static void AssertUndefined(Action read)
    {
        Exception e = Assert.ThrowsAny<Exception>(read);
        Assert.IsType<Kerf.Engine.Geometry.Objects.UndefinedValue3DException>(Kerf.Engine.Foundation.Refusal.Unwrapped(e));
    }

    [Fact]
    public void The_grid_is_empty_where_the_surface_cant_be_evaluated()
    {
        var grid = new SurfaceGrid(StillSurface());
        Assert.True(grid.EvaluateGrid(Params(0, 1, 2), Params(0, 1, 2, 3)).IsEmpty());
    }

    [Fact]
    public void An_empty_grid_is_an_undefined_value_never_points()
    {
        AssertUndefined(() => GridEvaluated.Checked(new NCollection_Array2<Point3D>()));
        AssertUndefined(() => GridEvaluated.Checked(new NCollection_Array1<Point3D>(), 3));
        // None asked, none given, rightly
        Assert.True(GridEvaluated.Checked(new NCollection_Array1<Point3D>(), 0).IsEmpty());
        var points = new NCollection_Array1<Point3D>(1, 2);
        Assert.Same(points, GridEvaluated.Checked(points, 2));
    }

    [Fact]
    public void GenExtCS_refuses_a_grid_it_cant_evaluate()
    {
        var curve = new CurveAdaptor(new LineCurve3D(new Point3D(0, 0, 5), new Direction3D(1, 0, 0)), -10, 10);
        AssertUndefined(() => new GenExtCS(curve, new SurfaceAdaptor(StillSurface()), 10, 10, 10, 1e-9, 1e-9));
    }

    [Fact]
    public void GenExtSS_refuses_a_grid_it_cant_evaluate_on_either_surface()
    {
        var plane = new SurfaceAdaptor(new PlaneSurface(new Plane3D(new CoordinateSystem(new Point3D(0, 0, 5), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)))),
                                       -10, 10, -10, 10);
        var still = new SurfaceAdaptor(StillSurface());
        // The second surface's grid (Initialize), then the first's (Perform)
        AssertUndefined(() => new GenExtSS(plane, still, 10, 10, 1e-9, 1e-9));
        AssertUndefined(() => new GenExtSS(still, plane, 10, 10, 1e-9, 1e-9));
    }

    [Fact]
    public void A_curves_grid_of_derivatives_is_empty_where_the_curve_cant_be_evaluated()
    {
        var curve = new OffsetCurve3D(Still(), 0.1, new Direction3D(0, 1, 0));
        var grid = new CurveGrid(curve);
        var parameters = new math_Vector(1, 4);
        for (int i = 1; i <= 4; i++)
        {
            parameters[i] = 0.2 * i;
        }

        // Its reader, the point-curve extrema's GridEvaluator.BuildGrid, went with ExtremaPC (decision 59003)
        Assert.True(grid.EvaluateGridD1(parameters.Array1()).IsEmpty(), "the offset of a curve standing still evaluates");
    }
}
