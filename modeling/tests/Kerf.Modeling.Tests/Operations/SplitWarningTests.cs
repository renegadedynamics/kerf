// An ordinary split by a face says nothing but what it did (kernel decision 82001). From Kerf 0.11 every one warned
// boolean.solid-builder-unused-faces: the split itself was silent, but the pieces are sorted into top and bottom by a common
// part with the splitter's half-space, an open solid, whose builder says it couldn't close the half-space's splits before
// the Boolean builds the common part from the split faces instead. Swarf's Up to a face met it on every pocket.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitWarningTests
{
    // Swarf's repro: a block's bottom face, 40 x 30 at z = -8, splitting a prism 10 x 6 from z = -9 to 8
    private static (Part Prism, Face Bottom) Repro()
    {
        Part block = new Box(40, 30, 16);
        var bottom = block.Faces().OrderBy(f => f.Center().Z).First();
        Sketch rect = new Rectangle(10, 6).Translated(new Vector3D(0, 0, 8));
        return (Extrude(rect.Faces(), -17).Value, bottom);
    }

    [Theory]
    [InlineData(Keep.All, new[] { 60.0, 960.0 })]
    [InlineData(Keep.Both, new[] { 60.0, 960.0 })]
    [InlineData(Keep.Top, new[] { 60.0 })]
    [InlineData(Keep.Bottom, new[] { 960.0 })]
    public void Swarfs_split_by_a_blocks_bottom_face_is_right_and_says_nothing(Keep keep, double[] volumes)
    {
        var (prism, bottom) = Repro();
        Assert.Empty(prism.Warnings);
        var split = Split(prism.Shape, bottom, keep);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Empty(split.Diagnostics);
        Assert.Empty(split.Value.Warnings);
        // The bottom face faces down, so its top is the side below it
        var made = split.Value.Solids().Select(s => s.Volume).ToArray();
        Assert.Equal(volumes.Length, made.Length);
        for (int i = 0; i < made.Length; i++)
            Assert.Equal(volumes[i], made[i], 6);
    }

    [Fact]
    public void An_up_to_through_a_rods_side_is_right_and_says_nothing()
    {
        // Swarf's boss up to a rod's side: a square 10 x 10 from z = 0 to 40 split by a cylinder of radius 8 along X at z = 20
        var rod = Placement.Translation(0, 0, 20) * Placement.Rotation(Axis3D.YAxis, Angle.FromDegrees(90)) * new Cylinder(8, 40);
        var side = rod.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        var boss = Extrude(new Rectangle(10, 10).Faces(), 40).Value;
        var split = Split(boss.Shape, side, Keep.All);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Assert.Empty(split.Diagnostics);
        var volumes = split.Value.Solids().Select(s => s.Volume).Order().ToArray();
        Assert.Equal(3, volumes.Length);
        // Under the rod, 10 (200 - ∫ √(64 - y²) dy over -5..5); inside it, 10 times the segment of the circle within |y| <= 5
        double under = 10 * (200 - 5 * Math.Sqrt(39) - 64 * Math.Asin(5.0 / 8));
        Assert.Equal(4000, volumes.Sum(), 6);
        Assert.Equal(under, volumes.Min(), 6);
    }

    [Theory]
    [InlineData(Keep.Top)]
    [InlineData(Keep.Bottom)]
    [InlineData(Keep.Both)]
    [InlineData(Keep.All)]
    public void A_split_whose_piece_is_broken_fails_whichever_side_is_kept(Keep keep)
    {
        // Decision 2257's cylinder of radius 50000 split by the side of an equal one whose axis is 3e-4 past its own: a
        // piece isn't valid. Keep.All always failed for it; Top, Bottom and Both kept it, warned only of the Boolean's
        // unused edges (decision 82002, placeholder)
        const double Radius = 50000;
        Part cylinder = new Cylinder(Radius, 2 * Radius);
        Part tool = Placement.At(new Point3D(3e-4, 0, Radius)) * (Placement.Rotation(Axis3D.XAxis, Angle.FromDegrees(90)) * new Cylinder(Radius, 4 * Radius));
        var side = tool.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        var split = Split(cylinder, side, keep);
        Assert.False(split.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidResult, split.Error!.Code);
        Assert.Contains("a piece of it isn't valid", split.Error.Message, StringComparison.Ordinal);
    }
}
