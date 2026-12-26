using Kerf.Geometry;
using Kerf.Topology;
using Xunit;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 247: a ball whose pole comes within 0.01 of a bar's side, cut from it or made common with it, ran for days (decisions 86701 to 86703).</summary>
public class SwarfIssues2Issue247Tests
{
    [Theory]
    [InlineData(5.0, 0, 1, -2, 3551.7913, 10.7747)]
    [InlineData(5.01, 0, 1, -2, 3551.8531, 10.7130)]
    [InlineData(5.0, 0, 0, 1, 3551.7913, 10.7747)]
    public async Task A_ball_with_its_pole_by_a_bar_s_side_ends(double y, double axisX, double axisY, double axisZ, double cut, double common)
    {
        Part bar = Extrude(new Ellipse(9, 9), 14).Value;
        var ball = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(8, y, 7), xDirection: new Direction3D(-1, 0, 0), zDirection: new Direction3D(axisX, axisY, axisZ))) * new Sphere(2));
        Task<(Result<Part> Cut, Result<Part> Common)> both = Task.Run(() => (bar.Subtract(ball), bar.Intersect(ball)));
        Assert.Same(both, await Task.WhenAny(both, Task.Delay(TimeSpan.FromSeconds(120))));
        (Result<Part> cutMade, Result<Part> commonMade) = await both;
        Assert.Equal(cut, cutMade.Value.Volume, 1e-3);
        Assert.Equal(common, commonMade.Value.Volume, 1e-3);
    }

    /// <summary>
    /// A ball two fifths in a ring, one of its poles by the ring's side: every Boolean of it with its sphere turned loses the same
    /// crossing, so the common came out the whole ball (1.2696) and agreed with the cut. It is asked for at points, and right or
    /// refused (decision 86703).
    /// </summary>
    [Fact]
    public void A_ball_turned_that_loses_a_crossing_is_not_kept()
    {
        var ring = new Torus(7.041811576132575, 3.1990583807408686);
        var ball = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(10.240937129438604, 0.11503082177372762, -0.6717256516221274), xDirection: new Direction3D(1, 0, 0), zDirection: new Direction3D(0, 0, 1))) * new Sphere(0.6717256516221274));
        Result<Part> common = ring.Intersect(ball), cut = ring.Subtract(ball);
        Assert.True(common.IsFailure || Math.Abs(common.Value.Volume - 0.504) < 0.02);
        Assert.True(cut.IsFailure || Math.Abs(ring.Volume - cut.Value.Volume - 0.504) < 0.02);
    }

    /// <summary>A Boolean that takes seconds stops soon after its limit (decision 86704).</summary>
    [Fact]
    public void A_limit_stops_a_long_cut()
    {
        Part bar = Extrude(new Ellipse(9, 9), 14).Value;
        var ball = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(8, 5, 7), xDirection: new Direction3D(-1, 0, 0), zDirection: new Direction3D(0, 1, -2))) * new Sphere(2));
        var clock = System.Diagnostics.Stopwatch.StartNew();
        Assert.Throws<TimeLimitExceededException>(() =>
        {
            using (Cancellation.Within(TimeSpan.FromMilliseconds(100)))
            {
                bar.Subtract(ball);
            }
        });
        Assert.InRange(clock.Elapsed.TotalSeconds, 0, 20);
    }
}
