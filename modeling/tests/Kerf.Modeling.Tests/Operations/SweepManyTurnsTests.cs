// GitHub issue 158 (new in 0.13.0): ridges, threads and springs of many turns, clear of their next turn, that were refused
// as crossing themselves (kernel decision 82505, placeholder)
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepManyTurnsTests
{
    // GitHub issue 158: a screw's ridge with level sides, 0.5 to 3.5 clear of its next turn, was refused from six turns up
    // ("face 1 crosses face 5"): the grid's cells along a level side held three quarters of a turn each (kernel decision
    // 82505). Half an outline as (radius, half its height there), from the axis outwards; the volume is the section's area
    // times its centroid's circle, a turn
    [Theory]
    [InlineData(6, 3, 11.7, new[] { 11.2, 1.25, 11.7, 1.25, 12.7, 0.25 })]
    [InlineData(6, 3, 11.7, new[] { 11.7, 1.25, 12.7, 1.25 })]
    [InlineData(6, 6, 11.7, new[] { 11.2, 1.25, 11.7, 1.25, 12.7, 0.25 })]
    [InlineData(12, 2, 8, new[] { 8, 0.6, 8.5, 0.6 })]
    [InlineData(12, 1.267, 6.98, new[] { 6.98, 0.628, 7.48, 0.628 })]
    [InlineData(3, 1.823, 6.56, new[] { 6.56, 0.911493, 7.06, 0.911493 })]
    [InlineData(5, 1.656, 3.56, new[] { 3.56, 0.827992, 4.06, 0.827992 })]
    public void A_ridge_with_level_sides_clear_of_its_next_turn_builds(double turns, double pitch, double radius, double[] side)
    {
        var half = Enumerable.Range(0, side.Length / 2).Select(i => (R: side[2 * i], H: side[2 * i + 1])).ToArray();
        double volume = half.Zip(half.Skip(1), (a, b) => 2 * Math.PI * turns * (b.R - a.R) / 3
                                                       * (a.R * a.H + (a.R + b.R) * (a.H + b.H) + b.R * b.H)).Sum();
        var outline = half.Select(p => new Point3D(p.R, -p.H, 0)).Concat(half.Reverse().Select(p => new Point3D(p.R, p.H, 0)));
        Sketch section = Frame3D.XZ * FillOutline([new Polyline(outline, close: true)]).Value;
        var swept = Sweep([section], new Helix(pitch, pitch * turns, radius), new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(((Part)swept.Value.Shape).IsValid);
        Assert.Equal(volume, ((Part)swept.Value.Shape).Volume, 1e-6 * volume);
    }

    // The same ridge 2.5 high at 2.4 a turn passes into its next turn by 0.1, and is refused
    [Fact]
    public void A_ridge_with_level_sides_that_reaches_its_next_turn_is_refused()
    {
        Sketch section = Frame3D.XZ * FillOutline([new Polyline([new Point3D(11.7, -1.25, 0), new Point3D(12.7, -1.25, 0), new Point3D(12.7, 1.25, 0), new Point3D(11.7, 1.25, 0)], close: true)]).Value;
        var swept = Sweep([section], new Helix(2.4, 14.4, 11.7), new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)) });
        Assert.Contains("sweep-folds", swept.Error?.ToString());
    }

    // A round wire wound square to its path, its turns the gap given apart, on a frame that doesn't turn about the path:
    // its volume is its section's area times the helix's length. The first two were refused ("face 1 crosses itself")
    [Theory]
    [InlineData(1.491, 12, 3.63, 5e-6)]
    [InlineData(1.256, 21, 4.7, 3.2e-5)]
    [InlineData(1.492, 7, 6.55, 5.3e-6)]
    [InlineData(2.5, 20, 5, 0.1)]
    public void A_round_spring_of_many_turns_builds(double pitch, double turns, double radius, double gap)
    {
        double lead = pitch / (2 * Math.PI), length = 2 * Math.PI * turns * Math.Sqrt(radius * radius + lead * lead);
        double wire = 0.5 * (pitch * radius / Math.Sqrt(radius * radius + lead * lead) - gap);
        var start = Placement.FromFrame(new Frame3D(new Point3D(radius, 0, 0), new Direction3D(new Vector3D(0, radius, lead)), new Direction3D(new Vector3D(1, 0, 0))));
        var swept = Sweep([start * new Circle(wire)], new Helix(pitch, pitch * turns, radius));
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(((Part)swept.Value.Shape).IsValid);
        double volume = Math.PI * wire * wire * length;
        Assert.Equal(volume, ((Part)swept.Value.Shape).Volume, 1e-5 * volume);
    }

    // From a comment on issue 158: a square 0.4 of the pitch, its side to the axis, 0.6 of the pitch clear of its next turn,
    // was refused at 8 turns ("face 2 crosses face 4") at Kerf's own tolerance and at 1e-4
    [Theory]
    [InlineData(null)]
    [InlineData(1e-4)]
    public void A_square_spring_facing_its_axis_builds(double? tolerance)
    {
        double lead = 5 / (2 * Math.PI), length = 2 * Math.PI * 8 * Math.Sqrt(100 + lead * lead);
        Wire path = ConnectEdges([new Helix(5, 40, 10).Edge]).Value[0];
        var section = (Sketch)(path.PlacementAt(0, frameMode: CurveFrameMode.Frenet) * new Rectangle(2, 2));
        var options = new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)), Corners = SweepCorners.Round, Tolerance = tolerance };
        var swept = Sweep(section, path, options);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(4 * length, swept.Value.Shape.Volume, 1e-6 * 4 * length);
    }

    // Guards decisions 82505 and 83001 (lane SFT) together: round pipes along closed torus knots, 0.05 thicker than the knot leaves room for.
    // Without 83001 their surface is fitted up to 12 off at this tolerance, and 82505's rule for the search's last step then
    // lets that surface build, up to a fifth short in volume. With both, the surface follows the path and the crossing is found
    [Theory]
    [InlineData(2, 7, 8, 3.6, 1.8581)]
    [InlineData(2, 7, 10, 2.6, 2.6092)]
    [InlineData(5, 3, 9.6, 3.5, 2.0167)]
    public void A_pipe_along_a_torus_knot_that_passes_into_itself_is_refused(int about, int through, double radius, double tube, double wire)
    {
        var swept = KnotPipe(about, through, radius, tube, wire);
        Assert.Contains("sweep-folds", swept.Error?.ToString());
    }

    // The same, 0.05 thinner than the knot leaves room for
    [Theory]
    [InlineData(5, 3, 7, 3, 1.6462, 227.754)]
    [InlineData(3, 2, 8, 3, 2.5394, 155.7706)]
    public void A_pipe_along_a_torus_knot_clear_of_itself_builds(int about, int through, double radius, double tube, double wire, double length)
    {
        var swept = KnotPipe(about, through, radius, tube, wire);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        double volume = Math.PI * wire * wire * length;
        Assert.Equal(volume, ((Part)swept.Value.Shape).Volume, 1e-4 * volume);
    }

    private static Result<Swept<ModelShape>> KnotPipe(int about, int through, double radius, double tube, double wire)
    {
        double ratio = (double)through / about;
        Point3D At(double t) => new((radius + tube * Math.Cos(ratio * t)) * Math.Cos(t), (radius + tube * Math.Cos(ratio * t)) * Math.Sin(t), tube * Math.Sin(ratio * t));
        int points = about * 20 * (through / about + 1);
        var knot = new Spline(Enumerable.Range(0, points).Select(i => At(2 * Math.PI * about * i / points)), periodic: true);
        var start = Placement.FromFrame(new Frame3D(At(0), new Direction3D(new Vector3D(0, radius + tube, tube * ratio)), new Direction3D(new Vector3D(1, 0, 0))));
        return Sweep([start * new Circle(wire)], knot);
    }
}
