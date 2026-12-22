// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.GeomAPI;

/// <summary>
/// Decision 94801: the sampled point/surface extrema (GenExtPS) add the surface's nearest point after OCCT's where every
/// extremum OCCT found is further than a point already in hand. OCCT's refinement looks for a zero of the distance's
/// gradient and can end at a saddle or at a bound short of the minimum; a caller taking the nearest extremum then had a far
/// foot. Checked here against a search of the whole surface apart from the extrema (a dense grid, then the local search).
/// </summary>
public class NearestFootTests
{
    // A bicubic Bézier patch about 30 x 30, and a point 8 above its corner region where OCCT's nearest extremum is 8.454
    // away and the surface passes within 7.953
    private static BezierSurface Patch() => Scaled(1);

    // The patch with its poles times a scale
    private static BezierSurface Scaled(double scale)
    {
        double[] c = [2, -1, -7, 4, 7, -4, 2, 20, -6, -4, 32, -9, 6, 0, -2, 8, 12, -5, 12, 17, -8, 9, 29, 5,
                      23, 3, 3, 23, 7, 4, 23, 24, -8, 16, 29, 7, 31, 2, 4, 27, 6, -5, 28, 20, 9, 30, 26, 0];
        var poles = new Point3D[16];
        for (int i = 0; i < 16; i++)
        {
            poles[i] = new Point3D(c[3 * i] * scale, c[3 * i + 1] * scale, c[3 * i + 2] * scale);
        }
        return new BezierSurface(new Grid<Point3D>(poles, 4, 4));
    }

    // The nearest point of the surface by a grid of 401 x 401 and the local search from its nearest node
    private static double Searched(Surface s, Point3D p)
    {
        var adaptor = new SurfaceAdaptor(s);
        double best = double.PositiveInfinity, bu = 0, bv = 0;
        const int N = 400;
        for (int i = 0; i <= N; i++)
        {
            for (int j = 0; j <= N; j++)
            {
                double d = p.DistanceSquaredTo(adaptor.Value((double)i / N, (double)j / N));
                if (d < best)
                {
                    (best, bu, bv) = (d, (double)i / N, (double)j / N);
                }
            }
        }
        var local = new GenLocateExtPS(adaptor);
        local.Perform(p, bu, bv);
        if (local.IsDone)
        {
            local.Point().Parameter(out double u, out double v);
            if (u is >= 0 and <= 1 && v is >= 0 and <= 1)
            {
                best = Math.Min(best, local.SquareDistance());
            }
        }
        return Math.Sqrt(best);
    }

    private static SurfacePoint[] AsOcct(Surface s, Point3D p)
    {
        GenExtPS.t_asOcct = true;
        try
        {
            return [.. s.Project(p)];
        }
        finally
        {
            GenExtPS.t_asOcct = false;
        }
    }

    [Fact]
    public void The_nearest_point_is_found_where_OCCTs_extrema_end_further()
    {
        BezierSurface s = Patch();
        var p = new Point3D(35, 20, -2);
        double truth = Searched(s, p);
        SurfacePoint[] occt = AsOcct(s, p);
        var now = s.Project(p);
        // OCCT's nearest extremum is half a unit further than the surface's nearest point
        Assert.True(occt[0].Distance - truth > 0.4, $"OCCT {occt[0].Distance:R}, searched {truth:R}");
        // Now the nearest is the searched one, a point of the surface at its parameters, and OCCT's extrema are all kept
        // (the local search from the grid's node stops a little short of it, so the added point may be nearer)
        Assert.InRange(now[0].Distance, truth - 1e-6, truth + 1e-9);
        Assert.True(s.Value(now[0].U, now[0].V).DistanceTo(now[0].Point) < 1e-12);
        Assert.Equal(occt.Length + 1, now.Length);
        Assert.All(occt, e => Assert.Contains(e, now));
    }

    [Theory]
    [InlineData(15.0, 15.0, 12.0)]
    [InlineData(10.0, 25.0, -20.0)]
    [InlineData(20.0, 5.0, 0.5)]
    public void Where_OCCTs_nearest_extremum_is_the_nearest_the_extrema_are_OCCTs(double x, double y, double z)
    {
        BezierSurface s = Patch();
        var p = new Point3D(x, y, z);
        SurfacePoint[] occt = AsOcct(s, p);
        var now = s.Project(p);
        Assert.Equal(Searched(s, p), occt[0].Distance, 1e-9);
        Assert.Equal(occt, now.ToArray());
    }

    // OCCT's nearest extremum, on the bound u = 0, is a saddle of the distance there: the gradient along the bound is zero
    // and the distance falls along it. A descent alone can't leave it; the step along the Hessian's negative direction does
    [Fact]
    public void A_saddle_on_a_bound_is_left_for_the_minimum_beside_it()
    {
        BezierSurface s = Patch();
        var p = new Point3D(5, 25, -20);
        double truth = Searched(s, p);
        SurfacePoint[] occt = AsOcct(s, p);
        var now = s.Project(p);
        Assert.InRange(occt[0].Distance - truth, 9e-5, 1e-4);
        Assert.InRange(now[0].Distance, truth - 1e-4, truth + 1e-9);
        Assert.Equal(0.0, now[0].U);
        Assert.Equal(occt.Length + 1, now.Length);
        Assert.All(occt, e => Assert.Contains(e, now));
    }

    // Decision 94802: ExtPS.NearestIndex, which ChFi3d's corner ends now read where OCCT read Point(1), is the nearest
    // extremum's index (here the added one, last); 0 where the search found none
    [Fact]
    public void The_nearest_extremums_index_is_the_nearest_not_the_first()
    {
        var adaptor = new SurfaceAdaptor(Patch());
        var p = new Point3D(35, 20, -2);
        var ext = new ExtPS(p, adaptor, 1e-9, 1e-9, ExtFlag.ExtFlag_MIN);
        Assert.True(ext.ExtCount > 1);
        int nearest = ext.NearestIndex();
        Assert.Equal(ext.ExtCount, nearest);
        for (int i = 1; i <= ext.ExtCount; i++)
        {
            Assert.True(ext.SquareDistance(nearest) <= ext.SquareDistance(i));
        }
        Assert.True(ext.SquareDistance(1) > ext.SquareDistance(nearest));
        Assert.Equal(0, new ExtPS().NearestIndex());
    }

    // Decision 97401: from a point so far off that its square distance to every point of a surface overflows (past about
    // 1.3e154; the first is one of the points a corpus scan classified in DamagedFiles/1822-loft.brep, whose box reaches
    // y = -1e300), every extremum OCCT's search finds is at an infinite square distance. The recovery read the nearest
    // extremum by an index none could set, and threw NCollection_Sequence::Value out of ExtPS and the classifier; now it
    // adds nothing, and the extrema are OCCT's
    [Theory]
    [InlineData(8.244571227684814, -5.958374052289116E+299, 1.9919839773976733)]
    [InlineData(1e200, 0.0, 0.0)]
    [InlineData(15.0, 15.0, 1e160)]
    public void Extrema_none_of_which_is_at_a_finite_distance_get_no_recovered_point_and_dont_throw(double x, double y, double z)
    {
        var adaptor = new SurfaceAdaptor(Patch());
        var p = new Point3D(x, y, z);
        ExtPS occt;
        GenExtPS.t_asOcct = true;
        try
        {
            occt = new ExtPS(p, adaptor, 1e-9, 1e-9, ExtFlag.ExtFlag_MIN);
        }
        finally
        {
            GenExtPS.t_asOcct = false;
        }
        // The failing configuration: extrema found, none at a finite distance
        Assert.True(occt.IsDone, "done");
        Assert.True(occt.ExtCount > 0, "found");
        for (int i = 1; i <= occt.ExtCount; i++)
        {
            Assert.False(double.IsFinite(occt.SquareDistance(i)), $"{i}: {occt.SquareDistance(i):R}");
        }

        var now = new ExtPS(p, adaptor, 1e-9, 1e-9, ExtFlag.ExtFlag_MIN);
        Assert.True(now.IsDone);
        Assert.Equal(occt.ExtCount, now.ExtCount);
    }

    // The near miss: scaled to 1e150, every square distance is finite (about 1e302), and the recovery still adds the
    // nearest point where OCCT's extrema end further, as at scale 1
    [Fact]
    public void Extrema_at_a_huge_but_finite_scale_still_get_the_recovered_point()
    {
        const double Scale = 1e150;
        BezierSurface s = Scaled(Scale);
        var p = new Point3D(35 * Scale, 20 * Scale, -2 * Scale);
        SurfacePoint[] occt = AsOcct(s, p);
        var now = s.Project(p);
        Assert.All(now, e => Assert.True(double.IsFinite(e.Distance)));
        Assert.Equal(occt.Length + 1, now.Length);
        Assert.InRange(now[0].Distance / Scale, Searched(Patch(), new Point3D(35, 20, -2)) - 1e-6, Searched(Patch(), new Point3D(35, 20, -2)) + 1e-6);
    }
}
