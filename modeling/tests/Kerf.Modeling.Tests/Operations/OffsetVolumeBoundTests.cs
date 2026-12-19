// The check a repaired offset must pass (decision 95801). Lane THK found it: seven ellipses lofted to square ends with the
// side one joined B-spline face (the fixture, written as BREP), hollowed outwards by 0.3 with its top open. The kernel's shell
// wasn't valid ("Unorientable shape") though its volume, 849.594, was the wall's; ShapeFix made of it a solid of the
// wall's outer side, its rounded floor edge and its floor (7891.04: the loft's 7820 and more) and left the rest, the loft's
// side, the ring round the opening and the inner floor, as a shell beside it. The repaired result passed every check and
// Hollow returned it. Lane THK's fix of the offset (OffsetTool.EnLargeFace not carried on past a seam) took this input's trigger away; these tests hold the
// check itself, on the repaired result as it was made.
using Kerf.Offsets;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class OffsetVolumeBoundTests
{
    private static Shape Read(string name)
    {
        using Stream stream = typeof(OffsetVolumeBoundTests).Assembly.GetManifestResourceStream($"Topology.Issues.{name}.brep")!;
        return ((IShape)Importers.ImportBrep(stream).Value).AsShape();
    }

    private static Part Loft(string name) => new([.. Importers.ImportBrep(typeof(OffsetVolumeBoundTests).Assembly
        .GetManifestResourceStream($"Topology.Issues.loft-{name}.brep")!).Value.Solids()]);

    private static Face Top(Part part) => part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;

    // The repaired result as it was: refused for the shell beside its solid
    [Fact]
    public void The_repaired_wall_with_a_shell_beside_it_is_refused()
    {
        var loft = Loft("seven-ellipses-square-joined");
        var repaired = Read("repaired-wall-seven-ellipses-square");
        Assert.True(repaired.IsValid);
        Assert.Equal(7891.04, repaired.Volume, 0.01);
        var wrong = OffsetVolumes.Check(loft.Solids()[0].AsShape(), 0.3, JoinKind.Arc, repaired, "The hollow solid", isWall: true);
        Assert.NotNull(wrong);
        Assert.Contains("3 faces in no solid", wrong!.Message);
    }

    // Its solid alone, valid and closed, the wall's outer side closed by its floor: 7891.04 where the faces bounding it
    // (2899.47) times 0.3 hold 869.84 (879.32 with the margins)
    [Fact]
    public void The_repaired_walls_solid_alone_is_refused_by_its_faces_area()
    {
        var loft = Loft("seven-ellipses-square-joined");
        var solid = Read("repaired-wall-seven-ellipses-square").Solids()[0].AsShape();
        Assert.Equal(7891.04, solid.Volume, 0.01);
        var wrong = OffsetVolumes.Check(loft.Solids()[0].AsShape(), 0.3, JoinKind.Arc, solid, "The hollow solid", isWall: true);
        Assert.NotNull(wrong);
        Assert.Contains("times the area", wrong!.Message);
    }

    // Through Hollow: never the solid of 7891. With this branch's offset the repair is refused and the hollow fails, loudly;
    // with lane THK's fix of the offset it is the wall, about 849.59 as the split loft's
    [Fact]
    public void Hollowed_outwards_it_is_the_wall_or_a_failure()
    {
        var loft = Loft("seven-ellipses-square-joined");
        var made = Kerf.Modeling.Operations.Hollow(loft, 0.3, new ModelOffsetOptions { Openings = [Top(loft)] });
        if (made.IsSuccess)
            Assert.InRange(made.Value.Volume, 845, 855);
        else
            Assert.Contains("isn't valid", made.Error!.Message);
    }

    // The right shells pass and hold well inside the bound: the split loft (the same surface cut in two, which shelled
    // before) both ways, with its top open, held against the result's area times the thickness
    [Theory]
    [InlineData("seven-ellipses-square-split", 0.3, 849.5943516)]
    [InlineData("seven-ellipses-square-split", -0.3, double.NaN)]
    [InlineData("ellipse-square-ends-split", -0.3, 564.8195736)]
    public void A_right_shell_passes_within_its_bound(string name, double thickness, double measured)
    {
        var loft = Loft(name);
        var made = Kerf.Modeling.Operations.Hollow(loft, thickness, new ModelOffsetOptions { Openings = [Top(loft)] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var volume = made.Value.Volume;
        if (!double.IsNaN(measured))
            Assert.Equal(measured, volume, 1e-6 * measured);
        // A thin wall holds about half its bound (its inner and outer faces each about the input's area)
        var ratio = volume / (Math.Abs(thickness) * made.Value.Area);
        Assert.InRange(ratio, 0.45, 0.55);
    }
}
