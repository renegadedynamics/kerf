// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2681: the intersections' polyhedra (IntPatch's and the curve-surface one's shared sampling) read a grid of
/// points a grid evaluator gave, which is empty where a point can't be evaluated, and indexed past it. They now refuse
/// with an undefined value, as a point that can't be evaluated is. The surface stands still over a band of its range
/// (the ModelingData tests' <c>EmptyGridTests</c>), so every grid over it meets the band.
/// </summary>
public class EmptyGridReaderTests
{
    private static RevolutionSurface StillSurface() =>
        new(new OffsetCurve3D(new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(0, 0, 0), new Point3D(0, 0, 0), new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(2, 0, 0)],
                                                 [0, 1, 2, 3], [4, 1, 1, 4], 3),
                              0.1, new Direction3D(0, 1, 0)),
            new Axis3D(new Point3D(-5, 0, 0), new Direction3D(0, 0, 1)));

    private static void AssertUndefined(Action read)
    {
        Exception e = Assert.ThrowsAny<Exception>(read);
        Assert.IsType<Kerf.Engine.Geometry.Objects.UndefinedValue3DException>(Kerf.Engine.Foundation.Refusal.Unwrapped(e));
    }

    private static NCollection_Array1<double> Params(int lower, params double[] values)
    {
        var array = new NCollection_Array1<double>(lower, lower + values.Length - 1);
        for (int i = 0; i < values.Length; i++)
        {
            array[lower + i] = values[i];
        }

        return array;
    }

    [Fact]
    public void IntPatchs_polyhedron_refuses_a_grid_it_cant_evaluate()
    {
        AssertUndefined(() => new Kerf.Engine.Intersection.Patches.Polyhedron(new SurfaceAdaptor(StillSurface()), 6, 6));
    }

    [Fact]
    public void The_shared_sampling_refuses_a_grid_it_cant_evaluate()
    {
        var eval = new SurfaceGrid(StillSurface());
        int n = 4 * 4;
        var box = new Box();
        AssertUndefined(() => PolyhedronUtils.InitUniform(eval, 0, 0, 6, 3, 3, 3, new Point3D[n + 1], new double[n + 1], new double[n + 1], new bool[n + 1], ref box));
        AssertUndefined(() => PolyhedronUtils.InitWithParams(eval, Params(0, 0, 2, 4, 6), Params(0, 0, 1, 2, 3), 3, 3,
                                                             new Point3D[n + 1], new double[n + 1], new double[n + 1], new bool[n + 1], ref box));
        // Along the curve's parameter, across the band where it stands still
        AssertUndefined(() => PolyhedronUtils.ComputeBorderDeflection(eval, 1.0, 0, 3, isUIso: true, 4));
    }
}
