// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// Placements on a polyline (a degree-1 B-spline) with a repeated point (decision 90523): Frenet's search for a nearby
/// point where the curve moves overflowed the stack there (FA review 1, N1).
/// </summary>
public class RepeatedPointPlacementTests
{
    // Review 1's wave, x = 0.25 i, z = 0.5 sin 0.3 i, with point 16 moved onto point 15 (the probe's dup2:1:30)
    private static Point3D[] Points()
    {
        var pts = Enumerable.Range(0, 30).Select(i => new Point3D(0.25 * i, 0, 0.5 * Math.Sin(0.3 * i))).ToArray();
        pts[16] = pts[15];
        return pts;
    }

    private static Curve Polyline(Point3D[] pts)
    {
        int spans = pts.Length - 1;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var mults = knots.Select((_, i) => i == 0 || i == spans ? 2 : 1).ToArray();
        return new Curve([ShapeFactory.FromCurve(new BSplineCurve3D(pts, knots, mults, 1)).Value]);
    }

    [Fact]
    public void PlacementsMatchTheChordsAndTheCurveWithoutTheRepeat()
    {
        var pts = Points();
        var curve = Polyline(pts);
        var without = Polyline([.. pts.Where((_, i) => i != 16)]);
        // independent: the chords' cumulative lengths give each length fraction's point and tangent
        var lengths = new double[pts.Length];
        for (int i = 1; i < pts.Length; i++)
        {
            lengths[i] = lengths[i - 1] + pts[i].DistanceTo(pts[i - 1]);
        }
        double total = lengths[^1];
        int checkedCount = 0;
        for (int k = 1; k < 200; k++)
        {
            double s = k / 200.0, at = s * total;
            int j = Array.FindLastIndex(lengths, l => l <= at);
            if (lengths.Any(l => Math.Abs(l - at) < 1e-6))
            {
                continue; // a corner
            }
            var chord = pts[j + 1] - pts[j];
            var expected = pts[j] + chord * ((at - lengths[j]) / chord.Magnitude);
            var p = curve.PlacementAt(s);
            Assert.True(p.Origin.DistanceTo(expected) < 1e-6, $"origin at {s}: {p.Origin} vs {expected}");
            Assert.True(p.Frame.ZDirection.Dot(new Direction3D(chord)) > 1 - 1e-9, $"tangent at {s}");
            Assert.True(Math.Abs(p.Frame.XDirection.Y) < 1e-9, $"x leaves the curve's plane at {s}");
            Assert.True(p.Frame.XDirection.Dot(without.PlacementAt(s).Frame.XDirection) > 1 - 1e-6, $"x vs the curve without the repeat at {s}");
            checkedCount++;
        }
        Assert.True(checkedCount > 190);
    }

    [Fact]
    public void AtTheRepeatedPointTheFrameIsWhereTheCurveLastMoved()
    {
        var pts = Points();
        var curve = Polyline(pts);
        double total = 0, upTo = 0;
        for (int i = 1; i < pts.Length; i++)
        {
            total += pts[i].DistanceTo(pts[i - 1]);
            if (i == 15)
            {
                upTo = total;
            }
        }
        foreach (var mode in new[] { CurveFrameMode.MinimalTwist, CurveFrameMode.Frenet })
        {
            var p = curve.Placements([upTo / total], frameMode: mode).Single();
            Assert.True(p.Origin.DistanceTo(pts[15]) < 1e-6, $"{mode}: {p.Origin}");
            double incoming = p.Frame.ZDirection.Dot(new Direction3D(pts[15] - pts[14]));
            double outgoing = p.Frame.ZDirection.Dot(new Direction3D(pts[17] - pts[16]));
            Assert.True(incoming > 1 - 1e-9 || outgoing > 1 - 1e-9, $"{mode}: {p.Frame.ZDirection}");
        }
    }

    [Fact]
    public void SweepAlongItIsAResultNotACrash()
    {
        var curve = Polyline(Points());
        // today a loud refusal (the zero-length span's piece of surface is degenerate); before, the stack overflowed
        var swept = Operations.Sweep((curve.PlacementAt(0) * new Circle(0.1)).Faces()[0], curve);
        Assert.True(swept.IsSuccess || swept.Error is not null);
    }
}
