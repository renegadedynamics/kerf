namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

public class PartialTorusTests
{
    [Fact]
    public void Part_of_the_minor_circle_is_a_slice_of_the_tube()
    {
        // The outer half, by Pappus: half the section's area, its centroid at 5 + 4 / 3 pi
        double expected = 2 * Math.PI * (5 + 4 / (3 * Math.PI)) * Math.PI / 2;
        Part torus = new Torus(5, 1, minorStartAngle: Angle.FromDegrees(-90), minorEndAngle: Angle.FromDegrees(90));
        Assert.Equal(expected, torus.Volume, 6);
        Assert.True(torus.IsValid);
        Assert.Equal(expected, global::Kerf.Construction.Primitives.Torus(5, 1, Frame3D.XY, new global::Kerf.Construction.TorusOptions { MinorStartAngle = Angle.FromDegrees(-90), MinorEndAngle = Angle.FromDegrees(90), MajorAngle = Angle.FromDegrees(360) }).Value.Shape.Volume, 6);
        // And a quarter of the way round
        Assert.Equal(expected / 4, global::Kerf.Construction.Primitives.Torus(5, 1, Frame3D.XY, new global::Kerf.Construction.TorusOptions { MinorStartAngle = Angle.FromDegrees(-90), MinorEndAngle = Angle.FromDegrees(90), MajorAngle = Angle.FromDegrees(90) }).Value.Shape.Volume, 6);
    }

    [Fact]
    public void The_whole_tube_is_unchanged() =>
        Assert.Equal(2 * Math.PI * Math.PI * 5, new Torus(5, 1).Volume, 6);

    // Decision 90652 (lane FBX, from SC4): a start of 360° with the end left at its default 360° made an empty solid, volume
    // 0 and no error, and Booleans with it then gave nothing; 0° to 720° wound the tube over itself (twice the volume). An arc
    // that doesn't run forward by more than nothing and at most a whole turn is refused, saying so
    [Theory]
    [InlineData(360.0, null)]
    [InlineData(90.0, 90.0)]
    [InlineData(0.0, 0.0)]
    [InlineData(0.0, 720.0)]
    [InlineData(30.0, 400.0)]
    [InlineData(400.0, 30.0)]
    [InlineData(90.0, 45.0)]
    public void A_minor_arc_not_running_forward_by_at_most_a_turn_is_refused(double start, double? end)
    {
        Angle? to = end is { } e ? Angle.FromDegrees(e) : null;
        var thrown = Assert.ThrowsAny<ArgumentException>(() => new Torus(20, 5, Angle.FromDegrees(start), to));
        Assert.Contains("minor arc must end after it starts", thrown.Message);
        Assert.False(Torus.Make(20, 5, Angle.FromDegrees(start), to).IsSuccess);
    }

    // A whole turn starting anywhere is the whole torus, as from 0°
    [Theory]
    [InlineData(360.0, 720.0)]
    [InlineData(-360.0, 0.0)]
    [InlineData(180.0, 540.0)]
    public void A_whole_turn_from_any_start_is_the_whole_torus(double start, double end) =>
        Assert.Equal(2 * Math.PI * Math.PI * 20 * 25, new Torus(20, 5, Angle.FromDegrees(start), Angle.FromDegrees(end)).Volume, 6);
}
