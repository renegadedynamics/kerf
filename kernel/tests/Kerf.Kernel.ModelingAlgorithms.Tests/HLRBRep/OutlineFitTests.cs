// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.HiddenLines.Topology;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The check of an outline's fit against the line walked on the face (unit 19K; OCCT #1699): a fit that follows the
/// walked points is kept, one that runs back on itself or leaves them falls back to the polyline through them. The
/// walked line here is a quarter of a circle of radius 10 in 50 points, its tolerance 1e-3 (1e-4 of its extent).
/// </summary>
public class OutlineFitTests
{
    private const double Tol = 1e-3;

    private static NCollection_Array1<Point3D> Walked()
    {
        NCollection_Array1<Point3D> points = new(1, 50);
        for (int i = 1; i <= 50; i++)
        {
            double a = Math.PI / 2 * (i - 1) / 49;
            points.SetValue(i, new Point3D(10 * Math.Cos(a), 10 * Math.Sin(a), 0));
        }

        return points;
    }

    // A polyline through the points, in order
    private static BSplineCurve3D Polyline(IReadOnlyList<Point3D> points)
    {
        double[] knots = [.. Enumerable.Range(1, points.Count).Select(i => (double)i)];
        int[] mults = [.. Enumerable.Range(0, points.Count).Select(i => i == 0 || i == points.Count - 1 ? 2 : 1)];
        return new BSplineCurve3D([.. points], knots, mults, 1);
    }

    private static List<Point3D> List(NCollection_Array1<Point3D> points) => [.. Enumerable.Range(1, points.Length()).Select(i => points[i])];

    [Fact]
    public void The_exact_arc_follows_the_walked_points()
    {
        // The quarter circle as a rational quadratic: its chords' sagitta, 1.3e-3, is past the tolerance and allowed
        var arc = new BSplineCurve3D([new Point3D(10, 0, 0), new Point3D(10, 10, 0), new Point3D(0, 10, 0)], [0.0, 1.0], [3, 3], 2,
                                     weights: [1, Math.Sqrt(0.5), 1]);
        Assert.True(DSFiller.FollowsLine(arc, Walked(), Tol));
    }

    [Fact]
    public void The_polyline_through_the_walked_points_follows_them()
    {
        NCollection_Array1<Point3D> walked = Walked();
        Assert.True(DSFiller.FollowsLine(Polyline(List(walked)), walked, Tol));
    }

    [Fact]
    public void A_fit_that_runs_back_on_itself_is_refused()
    {
        // From the 20th point back along the line to the 18th, then on: a hairpin 0.6 deep that never leaves the line
        NCollection_Array1<Point3D> walked = Walked();
        List<Point3D> points = List(walked);
        points.InsertRange(20, [points[17], points[19]]);
        Assert.False(DSFiller.FollowsLine(Polyline(points), walked, Tol));
    }

    [Fact]
    public void A_fit_that_leaves_the_walked_points_is_refused()
    {
        // Through every walked point but one, which it misses by 0.05 out of the plane
        NCollection_Array1<Point3D> walked = Walked();
        List<Point3D> points = List(walked);
        points[25] = points[25].Translated(new Vector3D(0, 0, 0.05));
        Assert.False(DSFiller.FollowsLine(Polyline(points), walked, Tol));

        // Within the tolerance it follows them
        points[25] = walked[26].Translated(new Vector3D(0, 0, 0.5 * Tol));
        Assert.True(DSFiller.FollowsLine(Polyline(points), walked, Tol));
    }
}
