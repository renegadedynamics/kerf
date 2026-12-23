// A closed loft whose sections turn on the way round (issue 112): each gap pairs its corners the nearest way, and the last must
// bring them back, so it turned back 67.5° what the others turned, a quarter of its volume lost, and said nothing. It warns
// (decision 83303), and the way round it, two open halves joined, gives the ring its symmetry allows.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class LoftRingTwistTests
{
    // An 8 mm square 40 mm from the Z axis, a quarter of the way round for each k, turned by degrees for each
    private static Shape Section(int k, double turn, double height = 8) => ((Sketch)(Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(90 * k))
        * (Placement.Translation(new Vector3D(40, 0, 0)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90))
        * (Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(turn * k)) * (Sketch)new Rectangle(8, height)))))).Shape;

    private static Result<LoftedPart> Ring(double turn, double height = 8, ModelLoftOptions? options = null) =>
        Loft(Enumerable.Range(0, 4).Select(k => Section(k, turn, height)),
            (options ?? new ModelLoftOptions()) with { Closed = true, Interpolation = LoftInterpolation.Straight });

    private static List<Diagnostic> TwistsBack(Result<LoftedPart> loft)
    {
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        return [.. loft.Diagnostics.Where(d => d.Code == ModelingDiagnostics.LoftRingTwistsBack)];
    }

    [Fact]
    public void A_ring_that_must_turn_back_in_its_last_gap_warns_with_both_twists()
    {
        var warning = Assert.Single(TwistsBack(Ring(22.5)));
        Assert.False(warning.IsError);
        double Of(string name) => warning.Values.Single(v => v.Name == name).Value;
        Assert.Equal(3, Of("section"));
        Assert.Equal(67.5, Math.Abs(Of("twist")), 0.2);
        Assert.Equal(22.5, Math.Abs(Of("alone")), 0.2);
        Assert.Contains("Between sections 4 and 1", warning.Message);
    }

    [Theory]
    [InlineData(0, 8)]
    [InlineData(2, 8)]      // back 6° in the last gap, where 2° would do: under what is warned of
    [InlineData(5, 6)]      // a rectangle turned: nothing nearer to close on
    [InlineData(90, 8)]     // turned by its own symmetry: the same squares
    public void A_ring_whose_last_gap_is_as_near_as_any_says_nothing(double turn, double height) =>
        Assert.Empty(TwistsBack(Ring(turn, height)));

    [Fact]
    public void Two_open_halves_joined_give_the_ring_its_last_gap_untwisted()
    {
        Part Half(params int[] of) => Loft(of.Select(k => Section(k % 4, 22.5)), new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        var whole = Half(0, 1, 2) + Half(2, 3, 4);
        var alone = Loft([Section(0, 22.5), Section(1, 22.5)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part.Volume;
        Assert.Equal(4 * alone, whole.Volume, 6);
        Assert.Single(whole.Solids());
        Assert.True(Ring(22.5).Value.Part.Volume < 0.96 * whole.Volume);
    }
}
