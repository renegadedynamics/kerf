// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

/// <summary>
/// A box less a ball wholly inside it: a closed spherical void, two shells (ff-review-9 N1). The volume is the box's less the
/// ball's, 4/3 π r³, computed here.
/// </summary>
public class BallVoidCutTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static readonly Alignment Min3 = new(Align.Minimum, Align.Minimum, Align.Minimum);

    // ff-review-9's ball rows: r 0.4, its far side at dr from tangent to a cylinder of radius 2 about the axis y 2, z 8
    public static TheoryData<double, double> Cases()
    {
        var data = new TheoryData<double, double>();
        foreach (double s in new[] { 1.0, 1e3 })
            foreach (double dr in new[] { -1e-4, 0, 1e-6 })
                data.Add(s, dr);
        return data;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void A_box_less_a_ball_inside_it_has_a_spherical_void(double s, double dr)
    {
        double rb = 0.4, d = 2 - rb + dr;
        double cy = 2 - d / Math.Sqrt(2), cz = 8 + d / Math.Sqrt(2);
        Part box = Placement.Translation(0, 0, 0) * new Box(40 * s, 10 * s, 10 * s, align: Min3);
        Part ball = Placement.Translation(20 * s, cy * s, cz * s) * new Sphere(rb * s);
        Part cut = box - ball;
        double expected = 4000 * s * s * s - 4.0 / 3 * Math.PI * Math.Pow(rb * s, 3);
        output.WriteLine($"{cut.Volume:R} for {expected:R}");
        Assert.True(cut.IsValid);
        Assert.Equal(expected, cut.Volume, 1e-9 * expected);
        Assert.Equal(2, cut.Shells().Count());
        Assert.False(cut.IsInside(new Point3D(20 * s, cy * s, cz * s)));
        Assert.True(cut.IsInside(new Point3D(5 * s, 1.25 * s, 1.25 * s)));
    }

    private static List<Edge> TopLoop(Part p, double s) => p.Edges().Where(e => e.GeometryKind == GeometryKind.Line
        && Math.Abs(e.Center().Z - 10 * s) < 1e-6 * s && e.Length > 9.99 * s).ToList();

    // ff-review-9 N1 as it ran: the review's symmetric difference of the rounded box with the void (r) and the rounded box less
    // the ball (rf). Where the ball is tangent to the round, or pokes 1e-6 past it, rf's void meets its outside and it has one
    // shell, and the cut of two solids equal to 1e-9 of their volume, a sphere tangent to the round in both, removes nothing:
    // the volume check refuses that, and rightly, as rf is the whole box less the ball and the point it names lies in both.
    // Pinned so that it stays loud or becomes right (empty), never wrong in silence
    [Theory]
    [MemberData(nameof(Cases))]
    public void The_rounded_box_with_a_void_less_its_twin_is_empty_or_refused(double s, double dr)
    {
        double rb = 0.4, d = 2 - rb + dr;
        double cy = 2 - d / Math.Sqrt(2), cz = 8 + d / Math.Sqrt(2);
        Part box = new Box(40 * s, 10 * s, 10 * s, align: Min3);
        Part ball = Placement.Translation(20 * s, cy * s, cz * s) * new Sphere(rb * s);
        Part bp = box - ball;
        Part r = Fillet(bp, TopLoop(bp, s), 2 * s).Value;
        Part rf = Fillet(box, TopLoop(box, s), 2 * s).Value - ball;
        Assert.Equal(r.Volume, rf.Volume, 1e-9 * r.Volume);
        foreach (Func<Part> cut in new Func<Part>[] { () => r - rf, () => rf - r })
        {
            try
            {
                double left = cut().Volume;
                Assert.True(Math.Abs(left) < 1e-6 * r.Volume, $"{left} left");
            }
            catch (ModelingException e)
            {
                output.WriteLine(e.Message);
                Assert.Contains("removed nothing", e.Message, StringComparison.Ordinal);
                Assert.True(dr >= 0, "refused where the void is closed");
            }
        }
    }
}
