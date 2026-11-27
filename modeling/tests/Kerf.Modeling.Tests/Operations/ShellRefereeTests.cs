// The check of a shell the kernel's offset made (decision 3225): one solid in is one solid out, and points across each face
// it made lie at the thickness from the input's surface, by Kerf's proved distances. A failure proves the shell wrong; a pass
// proves nothing beyond the points measured.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Geometry;
using Kerf.Modeling;

public class ShellRefereeTests
{
    private static Face Top(Shape shape) => shape.Faces().Where(f => f.GeomType == GeomType.Plane).MaxBy(f => f.Center().Z);

    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_right_shell_passes(JoinKind join)
    {
        var box = Solid.MakeBox(30, 20, 10);
        var shelled = new Part(box).Hollow([Top(box)], -1, kind: join == JoinKind.Arc ? Kind.Arc : Kind.Intersection);
        Assert.Null(ShellReferee.Check(box, shelled, -1, join, [Top(box)], 1e-4));
        var cylinder = Solid.MakeCylinder(10, 20);
        var cup = new Part(cylinder).Hollow([Top(cylinder)], -2, kind: Kind.Arc);
        Assert.Null(ShellReferee.Check(cylinder, cup, -2, JoinKind.Arc, [Top(cylinder)], 1e-4));
    }

    [Fact]
    public void A_shell_whose_walls_are_the_wrong_thickness_is_refused_with_how_far_off()
    {
        // The box shelled 1 thick, judged as though 1.5 were asked: each wall is 0.5 nearer than it should be
        var box = Solid.MakeBox(30, 20, 10);
        var shelled = new Part(box).Hollow([Top(box)], -1, kind: Kind.Arc);
        var wrong = ShellReferee.Check(box, shelled, -1.5, JoinKind.Arc, [Top(box)], 1e-4);
        Assert.NotNull(wrong);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, wrong!.Error.Code);
        Assert.True(wrong.Error.TryGetValue("largest", out var largest));
        Assert.Equal(0.5, largest, 1e-6);
    }

    [Fact]
    public void The_kernels_shell_of_a_letter_in_two_pieces_is_refused()
    {
        // The K3f sweep: Liberation Sans's h tapered 1° over 1, its concave corners curved, so the arc join is the kernel's;
        // shelled 0.1 inwards open at the top, it came back in two solids, silently
        var h = Kerf.Modeling.Tests.Topology.TaperProfiles.Letters("h")[0];
        var part = Extrude([h], 1, new ExtrudeOptions { Taper = 1 }).Value;
        var up = h.NormalAt().Normalized();
        var origin = h.OuterWire().Edges()[0].PositionAt(0);
        var top = part.Faces().Where(f => f.GeomType == GeomType.Plane && Math.Abs((f.Center() - origin).Dot(up) - 1) < 1e-6).ToList();
        var shelled = Offset(part, -0.1, new OffsetOptions { Openings = [.. top], Kind = Kind.Arc });
        Assert.False(shelled.IsSuccess);
        Assert.Equal(ModelingDiagnostics.OffsetFailed, shelled.Error!.Code);
        Assert.Contains("2 solids", shelled.Error.Message);
    }

    [Fact]
    public void A_shell_in_two_solids_is_refused()
    {
        var box = Solid.MakeBox(30, 20, 10);
        var pieces = TopoUtil.MakeCompound([Solid.MakeBox(10, 20, 10), Solid.MakeBox(10, 20, 10).Moved(new Location(new Point3D(20, 0, 0)))]);
        var wrong = ShellReferee.Check(box, pieces, -1, JoinKind.Arc, [Top(box)], 1e-4);
        Assert.NotNull(wrong);
        Assert.Contains("2 solids", wrong!.Error.Message);
    }
}
