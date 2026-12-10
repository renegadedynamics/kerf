// DraftPrism through all from a profile off the block, and with a taper (the kernel's decision 43001, placeholder; lane
// volchk): the kernel's draft prism ran OCCT's height, the shape's largest box extent along the tapered side, from the
// profile, so a profile above or below the block cut short or not at all, and a taper left a skin across the hole; each
// result valid. And the draft's and the prism's results are checked by volume (decision 43002), which passes them.
namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class DraftPrismReachTests
{
    private static Solid Block() => global::Kerf.Construction.Primitives.Box(1, 1, 1, Frame3D.At(new Point3D(-0.5, -0.5, 0))).Value.Shape;

    [Theory]
    [InlineData(1.5)]
    [InlineData(3.0)]
    [InlineData(-2.0)]
    public void A_pocket_through_all_from_a_profile_off_the_block_goes_through(double z)
    {
        // Was 0.875 from 1.5 above, and 1 (nothing cut) from 3 and from -2
        var profile = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(0, 0, z))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-0.5 * 0.5, 0.5 * 0.5)), checkResult: true).Value;
        var pocket = Block().DraftPrism(null, [profile], additive: false);
        Assert.True(pocket.IsValid);
        Check.AlmostEqual(1 - 0.25, pocket.Volume, 6);
    }

    [Theory]
    [InlineData(2.0)]
    [InlineData(5.0)]
    [InlineData(10.0)]
    public void A_tapered_pocket_through_all_leaves_no_skin(double taper)
    {
        // A square of 0.5 on the top, widening downwards by the taper with rounded corners (the profile's offset): its section
        // at depth s is 0.25 + 4·0.5·s·t + π(s·t)², so it takes 0.25 + t + π t²/3. It stopped 1 − cos(taper) short of the
        // bottom (0.0038 at 5 degrees), a floor across it
        var profile = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(0, 0, 1))))), (new Interval(-0.5 * 0.5, 0.5 * 0.5), new Interval(-0.5 * 0.5, 0.5 * 0.5)), checkResult: true).Value;
        var pocket = Block().DraftPrism(null, [profile], taper: Angle.FromDegrees(taper), additive: false);
        Assert.True(pocket.IsValid);
        double t = Math.Tan(taper * Math.PI / 180);
        Check.AlmostEqual(1 - (0.25 + t + Math.PI * t * t / 3), pocket.Volume, 6);
        Assert.DoesNotContain(pocket.Faces(), f => Math.Abs(f.NormalAt().Z) > 0.99 && f.Center().Z is > 1e-6 and < 1 - 1e-6);
    }

    [Fact]
    public void A_draft_of_a_rounded_blocks_side_drafts_its_tangent_loop_and_is_kept()
    {
        // One side asked, the draft carries it round the loop of sides and roundings tangent to it: the volume check counts
        // them all (a bound over the side asked alone would refuse it)
        var box = global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape;
        var block = (Solid)box.FilletedOrThrow(2, box.Edges().ParallelTo(Axis3D.ZAxis));
        var side = block.Faces().Where(f => Math.Abs(f.Center().X) < 1e-9).ToList();
        var drafted = block.Draft(side, Frame3D.At(new Point3D(0, 0, 0)), Angle.FromDegrees(3));
        Assert.True(drafted.IsValid);
        double tan = Math.Tan(3 * Math.PI / 180);
        double Area(double d) => Math.Pow(10 - 2 * d, 2) - (4 - Math.PI) * Math.Pow(2 - d, 2);
        Check.AlmostEqual(10.0 / 6 * (Area(0) + 4 * Area(5 * tan) + Area(10 * tan)), drafted.Volume, 4);
    }
}
