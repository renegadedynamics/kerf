using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Every edge at the top of a bar at once, with the foot of a round boss as wide as the bar in its middle. 0.13.1 built these 2 to 19 mm³ over, without a word.
/// Two answers are right: the top edges' rounds taken off first and the ball then rolled round the foot, or the same with what those rounds take from under
/// the boss filled back. Both are integrated from the ball's reach, without Kerf, to about 0.05.
/// </summary>
public class FilletBarBossLevelEdgesTests
{
    [Theory]
    [InlineData(45, 20, 12, 8, 1, 13297.26, 13295.63)]
    [InlineData(40, 13, 8, 8, 1, 5206.74, 5205.44)]
    [InlineData(40, 13, 8, 8, 2, 5161.28, 5154.00)]
    [InlineData(40, 19, 7, 10, 1, 8141.26, 8139.68)]
    [InlineData(80, 20, 14, 7, 1, 24568.04, 24566.41)]
    [InlineData(55, 18, 8, 5, 1, 9171.69, 9170.15)]
    [InlineData(55, 18, 8, 5, 2, 9109.04, 9100.41)]
    public void All_the_level_edges_of_a_bar_as_wide_as_its_boss_are_right_or_refused(double l, double w, double t, double h, double r, double convexFirst, double otherReading)
    {
        var standing = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part bar = new Box(l, w, t, align: standing) + Placement.Translation(0, 0, t) * new Cylinder(w / 2, h, align: standing);
        Edge[] level = [.. bar.Edges().Where(e => ((double[])[0, 0.5, 1]).All(at => Math.Abs(e.PositionAt(at).Z - t) < 1e-6))];
        Result<Part> made = Fillet(bar, level, r);
        if (made.IsFailure)
        {
            return;
        }
        double volume = made.Value.Volume;
        Assert.True(Math.Min(Math.Abs(volume - convexFirst), Math.Abs(volume - otherReading)) < 0.1, $"{volume:F4} is neither {convexFirst} nor {otherReading}");
    }
}
