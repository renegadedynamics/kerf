// A loft to a point led by a rail that meets the section between its corners (issue 111): the rail was left out, the loft
// passing 2.86 mm from it, and its report said a Deviation of 0. The loft now has an edge there (decision 83301), and a rail
// no edge runs along is refused (decision 83302). Each rail is measured here against the solid returned.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class LoftPointRailTests
{
    private static readonly Point3D Tip = new(0, 0, 30);

    private static Shape Square => new Rectangle(20, 20).Shape;

    private static Shape Point => ShapeFactory.VertexAt(Tip);

    // From a point of the section to the tip, bowed outwards: 0.8 of the way out half way up, where a straight side has half
    private static Spline Bowed(double x, double y) => new(new Point3D(x, y, 0), new Point3D(0.8 * x, 0.8 * y, 15), Tip);

    private static double Furthest(Shape solid, Spline rail) =>
        Enumerable.Range(0, 201).Max(k => solid.DistanceTo(ShapeFactory.VertexAt(rail.PositionAt(k / 200.0))));

    private static void Followed(Result<LoftedPart> loft, params Spline[] rails)
    {
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Shape solid = loft.Value.Part.Shape;
        Assert.True(solid.IsValid);
        Assert.Equal(rails.Length, loft.Value.Report.Rails.Count());
        for (int i = 0; i < rails.Length; i++)
        {
            Assert.InRange(Furthest(solid, rails[i]), 0, 1e-6);
            Assert.InRange(loft.Value.Report.Rails[i].Deviation.Value, 0, 1e-6);
        }
    }

    [Theory]
    [InlineData(10, 0)]     // the middle of a side
    [InlineData(10, 10)]    // a corner, as before
    [InlineData(10, 3.7)]
    [InlineData(-10, -7)]
    [InlineData(2, 10)]
    public void A_rail_to_the_point_is_followed_wherever_it_starts(double x, double y)
    {
        var rail = Bowed(x, y);
        foreach (var interpolation in new[] { LoftInterpolation.Smooth, LoftInterpolation.Straight })
        {
            Followed(Loft([Square, Point], new ModelLoftOptions { Rails = [new LoftRail(rail)], Interpolation = interpolation }), rail);
        }
    }

    [Theory]
    [InlineData(9.99)]      // the sliver between the rail and the corner may fold
    [InlineData(9.99999)]   // too near the corner for an edge of its own
    public void A_rail_that_cannot_be_followed_is_refused_and_not_left_out(double y) =>
        Assert.False(Loft([Square, Point], new ModelLoftOptions { Rails = [new LoftRail(Bowed(10, y))] }).IsSuccess);

    [Fact]
    public void Rails_at_corners_and_between_them_are_all_followed()
    {
        Spline[] rails = [Bowed(10, 0), Bowed(10, 10), Bowed(-10, 0), Bowed(3, -10)];
        Followed(Loft([Square, Point], new ModelLoftOptions { Rails = [.. rails.Select(r => new LoftRail(r))] }), rails);
    }

    [Fact]
    public void Without_a_rail_the_loft_to_a_point_is_the_pyramid_it_was()
    {
        var loft = Loft([Square, Point]);
        Assert.Equal(4000, loft.Value.Part.Volume, 9);
        Assert.Equal(5, loft.Value.Part.Faces().Count);
    }
}
