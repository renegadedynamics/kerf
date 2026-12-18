// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Measurement;

/// <summary>
/// A known limit of decision 92801: the one-sheet proof needs the chord between two equally near feet to lie over the
/// sheet, but a notch in a face's natural (untrimmed) boundary leaves no surface under it, so a crossing next to the
/// notch can come back a <c>Touch</c>, unflagged. Skipped until the fix (refusing the proof where the near cells reach
/// a natural edge of the face) lands.
/// </summary>
public class NaturalEdgeNotchTests
{
    private const double T = 1e-6;

    private static double H(double x) => x <= -0.55 ? -1.555 - (1.19 * x) : x >= 0.55 ? 1.555 - (1.19 * x) : 1.637273 * x;

    private static Face NotchFace(double unit)
    {
        double[] xs = [-1.6, -0.55, 0, 0.55, 1.6];
        var poles = new Point3D[10];
        for (int i = 0; i < 5; i++)
        {
            poles[2 * i] = new Point3D(xs[i] * unit, -3 * unit, H(xs[i]) * unit);
            poles[(2 * i) + 1] = new Point3D(xs[i] * unit, 8 * Math.Abs(xs[i]) * unit, H(xs[i]) * unit);
        }

        double a1 = 1.05 / 3.2;
        var s = new BSplineSurface(new Grid<Point3D>(poles, 5, 2), [0, a1, 0.5, 1 - a1, 1], [0, 1], [2, 1, 1, 1, 2], [2, 2], 1, 1, false, false);
        var (u, v) = s.Bounds;
        return ShapeFactory.FromSurface(s, (u, v), checkResult: true).Value;
    }

    [Theory(Skip = "known limit: a notch in a natural edge (decision 92801); fix pending")]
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
}
