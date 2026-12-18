// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Intersection.EdgeFace;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Sheet = Kerf.Engine.Intersection.EdgeFace.FreeformBand.Sheet;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Measurement;

/// <summary>
/// Decision 93701, the review's F1: a notch whose re-entrant corner is a pole. A fan face wraps round its pole more than a
/// half turn between two straight natural lips; each lip is convex on its own, yet a chord between the flanks passes over
/// the mouth, where there is no surface. The tangent-line rule (every pole of the box's parts on the inner side of every
/// tangent of a natural side) refuses the proof there, so the crossing is answered right or refused.
/// </summary>
public class PoleNotchTests
{
    private const double T = 1e-6;

    // A fan (pole at u = 0, the origin) round the origin, its mouth a wedge of half-angle alpha about +y: the lips v = 0
    // (theta = 90 - alpha) and v = 1 (theta = -270 + alpha) are straight rays from the pole. Near the lips z = s·x, so the
    // two lips at the mouth lie at opposite heights (the reviewer's notch, its re-entrant corner now a pole)
    internal static BSplineSurface PacMan(double alpha, double r, double s, double unit, double k = 0, int m = 8, int n = 1)
    {
        var poles = new Point3D[(n + 1) * (m + 1)];
        double span = 360 - (2 * alpha);
        for (int j = 0; j <= m; j++)
        {
            double th = (90 - alpha - (j * span / m)) * Math.PI / 180;
            double b = j <= 1 ? k : j >= m - 1 ? 0 : 0.3 * Math.Sin(Math.PI * j / m);
            for (int i = 0; i <= n; i++)
            {
                double f = r * i / (double)n;
                poles[(i * (m + 1)) + j] = new Point3D(f * Math.Cos(th) * unit, f * Math.Sin(th) * unit, f * ((s * Math.Cos(th)) + b) * unit);
            }
        }

        double[] knots = [.. Enumerable.Range(0, m + 1).Select(q => q / (double)m)];
        int[] mults = [.. Enumerable.Range(0, m + 1).Select(q => q == 0 || q == m ? 2 : 1)];
        double[] uk = [.. Enumerable.Range(0, n + 1).Select(q => q / (double)n)];
        int[] um = [.. Enumerable.Range(0, n + 1).Select(q => q == 0 || q == n ? 2 : 1)];
        return new BSplineSurface(new Grid<Point3D>(poles, n + 1, m + 1), uk, knots, um, mults, 1, 1, false, false);
    }

    // A fan face, its pole the re-entrant corner of a notch (its mouth 40 degrees wide), both lips straight; the box's image
    // a 320-degree wedge at the pole. The segment crosses the left flank (z = 0) once, transversally, then runs over the
    // mouth to end below the right flank (lifted to z = 2r); its projection never meets the right flank. Before the
    // tangent-line rule: Touch, unflagged
    [Fact]
    public void A_crossing_beside_a_notch_whose_reentrant_corner_is_a_pole_is_one_crossing_or_refused()
    {
        const double unit = 0.6 * T;
        BSplineSurface ps = PacMan(20, 40, 0, unit, 2, 8, 10);
        var (bu, bv) = ps.Bounds;
        Face face = ShapeFactory.FromSurface(ps, (bu, bv), checkResult: true).Value;
        double y = 1, wall = y * Math.Tan(20 * Math.PI / 180), qx = -wall - 0.03;
        double cx = Math.Sin(30 * Math.PI / 180), cz = Math.Cos(30 * Math.PI / 180);
        double t0 = -0.3, t1 = ((wall - qx) / cx) - 0.02;
        var start = new Point3D((qx + (t0 * cx)) * unit, y * unit, t0 * cz * unit);
        Edge edge = ShapeFactory.FromCurve(new LineCurve3D(start, new Direction3D(cx, 0, cz)), new Interval(0, (t1 - t0) * unit)).Value;

        // The pole's fan is one sheet over the box, which wraps the pole 320 degrees, but the far lip's poles lie outside the
        // near lip's tangent: the proof isn't used
        FreeformBand band = Band(ps);
        Assert.Equal(Sheet.PoleFan, band.ShownOver(0, 0.1, 0, 1));
        Assert.False(band.SheetedOver(0, 0.1, 0, 1));

        var r = edge.FindMeetings(face, new MeetingOptions { Tolerance = T });
        if (!r.IsSuccess)
        {
            Assert.Contains(r.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUndecided || x.Code == MeasurementDiagnostics.IntersectionUnsettled);
            return;
        }

        Assert.True(
            r.Value.Count(m => m.Kind == MeetingKind.Crossing) == 1 || r.Value.Any(m => m.Flags.HasFlag(MeetingFlags.MayBeTwoCrossings)),
            string.Join(", ", r.Value.Select(m => $"{m.Kind} {m.Side} {m.Flags}")));
    }

    internal static FreeformBand Band(Surface surface)
    {
        var (u, v) = surface.Bounds;
        Face face = ShapeFactory.FromSurface(surface, (u, v), checkResult: false).Value;
        var (free, why) = FreeformSurface.Of(Tool.Surface(face)!, face);
        Assert.True(free is not null, why);
        return new FreeformBand(free, T, 1.03 * T, new Work(long.MaxValue / 4, 64));
    }
}
