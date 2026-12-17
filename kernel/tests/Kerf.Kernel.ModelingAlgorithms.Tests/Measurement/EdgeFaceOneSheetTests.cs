// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Intersection.EdgeFace;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using Sheet = Kerf.Engine.Intersection.EdgeFace.FreeformBand.Sheet;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Measurement;

/// <summary>
/// The edge–face intersector's check that the surface near a piece is one sheet over a plane (decision 92801, review 8's
/// M2), on boxes of track parameters whose answer is known: a saddle's and a sphere's patches one sheet (polynomial and
/// rational, by the mean value form), a ramp's turn one sheet and its turn and a half not, a sphere's band round more than
/// half its axis not, a pole's fan one sheet (by degree), both poles not, and an offset's pole refused.
/// </summary>
public class EdgeFaceOneSheetTests
{
    private const double T = 1e-6;

    [Fact]
    public void A_saddle_is_one_sheet_by_the_mean_value_form()
    {
        Assert.Equal(Sheet.Injective, Band(Saddle()).ShownOver(0, 1, 0, 1));
        Assert.Equal(Sheet.Injective, Band(Saddle()).ShownOver(0.2, 0.3, 0.6, 0.9));
    }

    [Fact]
    public void A_ramps_part_of_a_turn_is_one_sheet_and_a_turn_and_a_half_is_not()
    {
        BezierSurface ramp = Ramp();
        // The whole of it lies over itself: no proof may pass
        Assert.Equal(Sheet.Unshown, Band(ramp).ShownOver(0, 1, 0, 1));
        // A turn and a little, a narrow ring: still over itself
        Assert.Equal(Sheet.Unshown, Band(ramp).ShownOver(0.1, 0.85, 0.4, 0.6));
        // A tenth of it, about an eighth of a turn
        Assert.NotEqual(Sheet.Unshown, Band(ramp).ShownOver(0.45, 0.55, 0, 1));
    }

    [Fact]
    public void A_rational_spheres_patch_away_from_its_poles_is_one_sheet_and_a_band_round_most_of_it_is_not()
    {
        BSplineSurface sphere = NurbsSphere();
        Assert.Equal(Sheet.Injective, Band(sphere).ShownOver(0.1, 0.2, 0.4, 0.6));
        Assert.NotEqual(Sheet.Unshown, Band(sphere).ShownOver(0.05, 0.3, 0.3, 0.7));
        // Round 216° of its axis at the equator: the front and back lie over each other along the mean normal
        Assert.Equal(Sheet.Unshown, Band(sphere).ShownOver(0, 0.6, 0.45, 0.55));
        // Round the whole axis (the closed seam taken), an annulus, no disc
        Assert.Equal(Sheet.Unshown, Band(sphere).ShownOver(0.5, 1.5, 0.6, 0.7));
    }

    [Fact]
    public void A_spheres_pole_is_one_sheet_by_its_fan_and_both_poles_are_not()
    {
        BSplineSurface sphere = NurbsSphere();
        Assert.Equal(Sheet.PoleFan, Band(sphere).ShownOver(0.3, 0.4, 0.99, 1));
        Assert.Equal(Sheet.PoleFan, Band(sphere).ShownOver(0.7, 0.75, 1 - 1e-9, 1));
        Assert.Equal(Sheet.PoleFan, Band(sphere).ShownOver(0.9, 1.2, 0, 0.01));
        Assert.Equal(Sheet.Unshown, Band(sphere).ShownOver(0.3, 0.4, 0, 1));
    }

    [Fact]
    public void An_offset_saddle_is_one_sheet_and_an_offset_spheres_pole_is_refused()
    {
        Assert.Equal(Sheet.Injective, Band(new OffsetSurface(Saddle(), 0.05)).ShownOver(0.2, 0.4, 0.2, 0.4));
        // Decision 92801: an offset's pole fan isn't shown (its boundary is no Bézier curve): refused, never read across
        Assert.Equal(Sheet.Unshown, Band(new OffsetSurface(NurbsSphere(), 0.2, skipContinuityCheck: true)).ShownOver(0.3, 0.4, 0.99, 1));
    }

    private static FreeformBand Band(Surface surface)
    {
        var (u, v) = surface.Bounds;
        Face face = ShapeFactory.FromSurface(surface, (u, v), checkResult: false).Value;
        var (free, why) = FreeformSurface.Of(Tool.Surface(face)!, face);
        Assert.True(free is not null, why);
        return new FreeformBand(free, T, 1.03 * T, new Work(long.MaxValue / 4, 64));
    }

    // z = x² − y² over [−1, 1]², a biquadratic Bézier
    private static BezierSurface Saddle()
    {
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                double x = i - 1, y = j - 1;
                // The quadratic's middle pole is the curve's twice over its ends' mean, less it: x² at x = 0 has pole −1
                double zx = i == 1 ? -1 : 1, zy = j == 1 ? -1 : 1;
                poles[(i * 3) + j] = new Point3D(x, y, zx - zy);
            }
        }

        return new BezierSurface(new Grid<Point3D>(poles, 3, 3));
    }

    // A ramp: its poles round a circle over 1.25 turns (degree 16 along u), radius 1 to 1.5 along v, rising 0.01 a turn;
    // its normals all within a few degrees of z, its turns over each other
    private static BezierSurface Ramp()
    {
        const int n = 16;
        var poles = new Point3D[(n + 1) * 2];
        for (int i = 0; i <= n; i++)
        {
            double a = 2.5 * Math.PI * i / n;
            for (int j = 0; j < 2; j++)
            {
                double r = 1.2 * (1 + (0.5 * j));
                poles[(i * 2) + j] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), 0.01 * a / (2 * Math.PI));
            }
        }

        return new BezierSurface(new Grid<Point3D>(poles, n + 1, 2));
    }

    // The unit NURBS sphere: the 9-pole quadratic circle round u (closed, not periodic), the 5-pole semicircle along v, its
    // poles at v = 0 and 1
    private static BSplineSurface NurbsSphere()
    {
        double h = Math.Sqrt(0.5);
        double[] cx = [1, 1, 0, -1, -1, -1, 0, 1, 1], cy = [0, 1, 1, 1, 0, -1, -1, -1, 0];
        double[] rr = [0, 1, 1, 1, 0], zz = [-1, -1, 0, 1, 1], wv = [1, h, 1, h, 1];
        var poles = new Point3D[9 * 5];
        var weights = new double[9 * 5];
        for (int i = 0; i < 9; i++)
        {
            for (int j = 0; j < 5; j++)
            {
                poles[(i * 5) + j] = new Point3D(0.1 + (cx[i] * rr[j]), -0.2 + (cy[i] * rr[j]), 0.05 + zz[j]);
                weights[(i * 5) + j] = (i % 2 == 0 ? 1 : h) * wv[j];
            }
        }

        return new BSplineSurface(new Grid<Point3D>(poles, 9, 5), [0, 0.25, 0.5, 0.75, 1], [0, 0.5, 1], [3, 2, 2, 2, 3], [3, 2, 3], 2, 2, false, false, new Grid<double>(weights, 9, 5));
    }
}
