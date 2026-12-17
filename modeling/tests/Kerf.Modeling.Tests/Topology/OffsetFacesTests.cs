using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Some of a part's faces moved along their normals (<see cref="Operations.OffsetFaces(Part, IEnumerable{Face}, double)"/>,
/// kernel decision 90704): SolidCore's fixture 3468, a boss's wall moved with the round at its foot following.
/// </summary>
public class OffsetFacesTests
{
    private static Part Boss()
    {
        Part body = new Box(60, 40, 10, align: Align.Minimum) + new Cylinder(10, 10, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Located(Placement.At(new Point3D(30, 20, 10)));
        return Fillet(body, body.Edges().Where(GeometryKind.Circle).Where(e => Math.Abs(e.Center().Z - 10) < 1e-6), 2).Value;
    }

    [Theory]
    [InlineData(1, 27863.06545197909)]
    [InlineData(-1, 26595.641325690092)]
    public void A_boss_wall_moves_and_its_round_follows(double distance, double expected)
    {
        // SolidCore's closed form: the box, the boss at 10 + d, the round's corner region carried round the axis by Pappus
        Part boss = Boss();
        Face wall = boss.Faces().Where(GeometryKind.Cylinder).Single();
        Result<Part> made = OffsetFaces(boss, [wall], distance);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(expected, made.Value.Volume, 1e-6);
        Assert.Equal(9, made.Value.Faces().Count);

        // The shorthand gives the same
        Assert.Equal(expected, boss.OffsetFaces([wall], distance).Volume, 1e-6);
    }

    [Fact]
    public void A_face_of_another_part_is_the_selections_fault()
    {
        Part boss = Boss(), other = new Box(5, 5, 5);
        Result<Part> made = OffsetFaces(boss, [other.Faces().First()], 1);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.ForeignSelection, made.Error!.Code);
    }

    // Since 0.12.1's fillet past a face's end (kernel decision 3183): the front moved in 28 beside an upright round of 3 leaves the box
    // 2 deep; the round is put back as the fillet builds it, to the closed form 1600 - 20 (6 - the integral of sqrt(9 - v^2) from 1 to
    // 3), and the fillet's warning reaches the part (review 2)
    [Fact]
    public void A_round_past_a_faces_end_warns()
    {
        Part box = new Box(40, 30, 20, align: Align.Minimum);
        Part rounded = Fillet(box, box.Edges().Where(e => Math.Abs(e.Center().X - 40) < 1e-6 && Math.Abs(e.Center().Y) < 1e-6), 3).Value;
        Face front = rounded.Faces().Where(GeometryKind.Plane).Single(f => Math.Abs(f.Center().Y) < 1e-6);
        Result<Part> made = OffsetFaces(rounded, [front], -28);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(1562.502076313208, made.Value.Volume, 1e-6);
        Assert.Contains(made.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    [Fact]
    public void Misuse_throws()
    {
        Part box = new Box(10, 10, 10);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => OffsetFaces(box, [], 1));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => OffsetFaces(box, [box.Faces().First()], 0));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => OffsetFaces(box, [box.Faces().First()], 1e-8));
    }

    // A part of two solids (review 1, S3): the face's own solid is moved, the other kept, and nothing is thrown
    [Fact]
    public void On_a_part_of_two_solids_the_faces_solid_moves()
    {
        Part two = new Box(40, 30, 20, align: Align.Minimum) + new Box(10, 10, 10, align: Align.Minimum).Located(Placement.At(new Point3D(100, 0, 0)));
        Assert.Equal(2, two.Solids().Count);
        Face top = two.Faces().Single(f => Math.Abs(f.Center().Z - 20) < 1e-9);
        Result<Part> made = OffsetFaces(two, [top], 2);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(2, made.Value.Solids().Count);
        Assert.Equal(40 * 30 * 22 + 1000, made.Value.Volume, 1e-6);
    }
}
