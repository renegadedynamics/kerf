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
/// Decision 93701 (the reviewer's repro of decision 92801's limit): the one-sheet proof needs the chord between two equally
/// near feet to lie over the sheet, but a notch in a face's natural (untrimmed) boundary leaves no surface under it, so a
/// crossing next to the notch came back a <c>Touch</c>, unflagged. Where the near cells reach a natural edge, neither a seam
/// nor a pole, its image must now be shown convex towards the sheet: each case is answered with its one crossing, or refused.
/// </summary>
public class NaturalEdgeNotchTests
{
    private const double T = 1e-6;

    private static double H(double x) => x <= -0.55 ? -1.555 - (1.19 * x) : x >= 0.55 ? 1.555 - (1.19 * x) : 1.637273 * x;

    private static Face NotchFace(double unit)
    {
        BSplineSurface s = NotchSurface(unit);
        var (u, v) = s.Bounds;
        return ShapeFactory.FromSurface(s, (u, v), checkResult: true).Value;
    }

    private static BSplineSurface NotchSurface(double unit)
    {
        double[] xs = [-1.6, -0.55, 0, 0.55, 1.6];
        var poles = new Point3D[10];
        for (int i = 0; i < 5; i++)
        {
            poles[2 * i] = new Point3D(xs[i] * unit, -3 * unit, H(xs[i]) * unit);
            poles[(2 * i) + 1] = new Point3D(xs[i] * unit, 8 * Math.Abs(xs[i]) * unit, H(xs[i]) * unit);
        }

        double a1 = 1.05 / 3.2;
        return new BSplineSurface(new Grid<Point3D>(poles, 5, 2), [0, a1, 0.5, 1 - a1, 1], [0, 1], [2, 1, 1, 1, 2], [2, 2], 1, 1, false, false);
    }

    [Theory]
    [InlineData(5.6, 15.0, -0.75, -0.3, 1.9)]
    [InlineData(5.4, 20.0, -0.75, -0.3, 1.9)]
    [InlineData(5.8, 10.0, -0.9, -0.2, 2.0)]
    public void A_segment_crossing_one_flank_of_a_notched_sheet_crosses_once_or_is_refused(double y, double phi, double qx, double t0, double t1)
    {
        const double unit = 0.6 * T;
        Face face = NotchFace(unit);
        double cx = Math.Sin(phi * Math.PI / 180), cz = Math.Cos(phi * Math.PI / 180);
        var start = new Point3D((qx + (t0 * cx)) * unit, y * unit, (H(qx) + (t0 * cz)) * unit);
        Edge edge = ShapeFactory.FromCurve(new LineCurve3D(start, new Direction3D(cx, 0, cz)), new Interval(0, (t1 - t0) * unit)).Value;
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

    // A flat rational quadratic patch (uneven weights: no plane is recognised) in z = 0 over x in [0, 1], its v = 1 edge from (0, 1) to (1, 1) through a middle pole at
    // y = 1 + 2·bulge: bulging out (convex), straight, or in (concave, a smooth notch); all times 2T, so the cells near
    // any point within T of it reach its natural edges
    private static Face EdgePatch(double bulge)
    {
        BezierSurface s = EdgeSurface(bulge);
        return ShapeFactory.FromSurface(s, s.Bounds, checkResult: true).Value;
    }

    private static BezierSurface EdgeSurface(double bulge)
    {
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            double x = i / 2.0, k = 2 * T;
            poles[3 * i] = new Point3D(x * k, 0, 0);
            poles[(3 * i) + 1] = new Point3D(x * k, 0.5 * k, 0);
            poles[(3 * i) + 2] = new Point3D(x * k, (i == 1 ? 1 + (2 * bulge) : 1) * k, 0);
        }

        double[] w = [1, 1.3, 1, 0.8, 1.2, 0.9, 1, 1.1, 1];
        return new BezierSurface(new Grid<Point3D>(poles, 3, 3), new Grid<double>(w, 3, 3));
    }

    [Theory]
    [InlineData(0.0, 0.3)]
    [InlineData(0.0, 0.7)]
    [InlineData(0.1, 0.3)]
    [InlineData(0.1, 0.7)]
    public void A_segment_crossing_a_flat_face_within_T_of_a_straight_or_convex_natural_edge_is_answered(double bulge, double inside)
    {
        // Decision 93701 keeps these answered: the edge's image is convex towards the sheet, so the one-sheet proof stands
        Face face = EdgePatch(bulge);
        double y = ((1 + bulge) * 2 * T) - (inside * T);
        var start = new Point3D(T - (0.3 * T), y, -T);
        Edge edge = ShapeFactory.FromCurve(new LineCurve3D(start, new Direction3D(0.3, 0, 1)), new Interval(0, 2 * T * Math.Sqrt(1.09))).Value;
        var r = edge.FindMeetings(face, new MeetingOptions { Tolerance = T });
        Assert.True(r.IsSuccess, r.IsSuccess ? "" : r.Diagnostics[0].Message);
        Assert.Equal(1, r.Value.Count(m => m.Kind == MeetingKind.Crossing));
    }

    [Theory]
    [InlineData(0.3)]
    [InlineData(0.7)]
    public void A_segment_crossing_a_flat_face_within_T_of_a_concave_natural_edge_crosses_once_or_is_refused(double inside)
    {
        Face face = EdgePatch(-0.1);
        double y = (0.9 * 2 * T) - (inside * T);
        var start = new Point3D(T - (0.3 * T), y, -T);
        Edge edge = ShapeFactory.FromCurve(new LineCurve3D(start, new Direction3D(0.3, 0, 1)), new Interval(0, 2 * T * Math.Sqrt(1.09))).Value;
        var r = edge.FindMeetings(face, new MeetingOptions { Tolerance = T });
        if (!r.IsSuccess)
        {
            Assert.Contains(r.Diagnostics, x => x.Code == MeasurementDiagnostics.IntersectionUndecided || x.Code == MeasurementDiagnostics.IntersectionUnsettled);
            return;
        }

        Assert.Equal(1, r.Value.Count(m => m.Kind == MeetingKind.Crossing));
    }

    [Fact]
    public void The_one_sheet_proof_is_refused_over_a_notch_in_the_natural_edge_and_kept_beside_it()
    {
        FreeformBand band = Band(NotchSurface(0.6 * T));
        // Across the notch (the knot at u = 0.5, the edge's image turning back there): one to one, but not convex
        Assert.NotEqual(Sheet.Unshown, band.ShownOver(0.4, 0.6, 0.9, 1));
        Assert.False(band.SheetedOver(0.4, 0.6, 0.9, 1));
        // One flank's straight stretch of the edge, and across the notch away from the natural edge: kept
        Assert.True(band.SheetedOver(0.05, 0.3, 0.9, 1));
        Assert.True(band.SheetedOver(0.4, 0.6, 0.3, 0.6));
    }

    [Fact]
    public void The_one_sheet_proof_is_kept_along_a_straight_natural_edge_and_refused_along_a_curved_one()
    {
        Assert.True(Band(EdgeSurface(0)).SheetedOver(0.3, 0.7, 0.8, 1));
        Assert.True(Band(EdgeSurface(0)).SheetedOver(0, 1, 0, 1));
        Assert.NotEqual(Sheet.Unshown, Band(EdgeSurface(-0.1)).ShownOver(0.3, 0.7, 0.8, 1));
        Assert.False(Band(EdgeSurface(-0.1)).SheetedOver(0.3, 0.7, 0.8, 1));
        // The concave edge is the top one only: the bottom is straight
        Assert.True(Band(EdgeSurface(-0.1)).SheetedOver(0.3, 0.7, 0, 0.2));
        // A convex bulge: the edge's own control polygon lies outside its tangents, so the poles' hull can't show it
        // (decision 93701's known limit); the walk halves on
        Assert.False(Band(EdgeSurface(0.1)).SheetedOver(0.3, 0.7, 0.8, 1));
    }

    private static FreeformBand Band(Surface surface)
    {
        var (u, v) = surface.Bounds;
        Face face = ShapeFactory.FromSurface(surface, (u, v), checkResult: false).Value;
        var (free, why) = FreeformSurface.Of(Tool.Surface(face)!, face);
        Assert.True(free is not null, why);
        return new FreeformBand(free, T, 1.03 * T, new Work(long.MaxValue / 4, 64));
    }
}
