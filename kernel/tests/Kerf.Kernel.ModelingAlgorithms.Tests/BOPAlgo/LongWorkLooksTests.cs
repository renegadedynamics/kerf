// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Geometry;
using Kerf.Tests.Shared;
using Kerf.Engine.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 89215: the work around a long Boolean's walks looks at cancellation as it goes: uniting faces, measuring an edge,
/// fitting a curve and searching a spline edge's nearest points. Looks are counted, not timed, on a clock only a look reads, so
/// the machine's load can't fail these tests.
/// </summary>
public class LongWorkLooksTests
{
    // How often `work` looks; and stopped at any of several of its looks, it stops there
    private static int Looks(Action work)
    {
        var clock = new LimitClock(int.MaxValue);
        using (Cancellation.WithinOn(TimeSpan.FromHours(1), clock))
        {
            work();
        }
        int looks = clock.Readings;
        for (int k = 0; k < 8 && looks > 3; k++)
        {
            int still = 2 + (int)((looks - 3L) * k / 7);
            var stops = new LimitClock(still);
            using (Cancellation.WithinOn(TimeSpan.FromHours(1), stops))
            {
                Assert.Throws<TimeLimitExceededException>(work);
            }
            Assert.InRange(stops.Readings, still, still + 1);
        }
        return looks;
    }

    [Fact]
    public void Uniting_faces_looks_for_every_face()
    {
        // A strip of boxes not united: 12 of them, with their tops, bottoms and sides to merge
        Shape strip = Solid.Box(1, 1, 1).Value.Shape;
        for (int i = 1; i < 12; i++)
        {
            strip = strip.Fuse(Solid.Box(1, 1, 1).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(i, 0, 0)))),
                               new BooleanOptions { Simplify = false }).Value.Shape;
        }
        int faces = strip.AllFaces().Count();
        Assert.True(faces > 40, $"{faces} faces");
        int merged = 0;
        int looks = Looks(() =>
        {
            var unify = new UnifySameDomain(strip, true, true, true);
            unify.Build();
            merged = unify.Shape().AllFaces().Count();
        });
        Assert.Equal(6, merged);
        Assert.True(looks >= 6, $"{looks} looks for {faces} faces united into {merged}");
    }

    private static BSplineCurve3D Wave(int points) => BSplineCurve3D.Interpolate(
        [.. Enumerable.Range(0, points).Select(i => new Point3D(i, 3 * Math.Sin(i * 1.3), Math.Cos(i * 0.7)))]).Value;

    [Fact]
    public void Measuring_a_long_spline_looks_for_every_one_of_its_spans()
    {
        var curve = new CurveAdaptor(Wave(80));
        Assert.InRange(Looks(() => AbscissaPoint.Length(curve)), 70, 200);
    }

    [Fact]
    public void Fitting_a_curve_looks_at_every_solution()
    {
        Point3D[] points = [.. Enumerable.Range(0, 300).Select(i => new Point3D(i * 0.1, Math.Sin(i * 0.13), Math.Cos(i * 0.07)))];
        int looks = Looks(() => BSplineCurve3D.Approximate(points));
        Assert.True(looks > 5, $"{looks} looks");
    }
}
