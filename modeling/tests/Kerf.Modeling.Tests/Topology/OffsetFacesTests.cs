using Kerf.Fillets;
using Kerf.Modeling;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Some of a part's faces moved along their normals (<see cref="Operations.OffsetFaces(Part, IEnumerable{Face}, double)"/>,
/// kernel decision 3599): SolidCore's fixture 3468, a boss's wall moved with the round at its foot following.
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

    // Issue 192 (kernel decision 3737): a slot's floor, 3 above the plate's bottom, moved down 4 gave a valid solid of 8520, where a
    // hole through the plate leaves 8640
    [Fact]
    public void A_slots_floor_moved_through_the_bottom_is_refused_with_how_far_it_can_go()
    {
        Part plate = new Box(60, 20, 8, align: Align.Minimum) - new Box(20, 6, 20, align: Align.Minimum).Located(Placement.At(new Point3D(20, 7, 3)));
        Face floor = plate.Faces().Single(f => Math.Abs(f.Center().Z - 3) < 1e-9);
        Result<Part> made = OffsetFaces(plate, [floor], -4);
        Assert.True(made.IsFailure);
        Assert.Equal(OffsetDiagnostics.FacesMeet, made.Error!.Code);
        Assert.Equal(3, Assert.Single(made.Error.Values, v => v.Name == DiagnosticValue.Limit).Value, 1e-9);
        Assert.Equal(9600 - 120 * 7.997, OffsetFaces(plate, [floor], -2.997).Value.Volume, 1e-6);
    }

    // Issue 183 (kernel decision 3738): a block whose top is a + p h by b - q h at a height h above it. Its area grows and then
    // shrinks, or the other way about, so that the volume swept isn't between the areas before and after; expected by integrating
    // (a + p h)(b - q h) by hand
    [Theory]
    [InlineData(10, 2, 14, 2, 2)]
    [InlineData(8, 3, 20, 3, 4)]
    [InlineData(14, 2, 10, 2, -2)]
    [InlineData(12, 1, 15, 1.5, 3)]
    [InlineData(9, 0.5, 9.5, 0.5, 1)]
    public void A_wedged_blocks_top_moves_though_its_area_passes_a_peak(double a, double p, double b, double q, double distance)
    {
        Point3D[] At(double h) => [new(0, 0, h), new(a + p * h, 0, h), new(0, b - q * h, h), new(a + p * h, b - q * h, h)];
        double bottom = Math.Min(distance, 0) - 1;
        Part block = new ConvexPolyhedron([.. At(bottom), .. At(0)]);
        Face top = block.Faces().Single(f => Math.Abs(f.Center().Z) < 1e-9);
        Result<Part> made = OffsetFaces(block, [top], distance);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double Below(double h) => a * b * h + (p * b - a * q) * h * h / 2 - p * q * h * h * h / 3;
        Assert.Equal(Below(distance) - Below(bottom), made.Value.Volume, 1e-6);
    }

    // Issue 199: the end of a prism with a smooth closed spline for its outline. The check measured the end's area by a fixed number
    // of points, up to 1.3e-4 out for 10 to 15 points, and refused the right solid. Expected from a polygon of 8000 corners, 1e-7 out
    [Theory]
    [InlineData(9)]
    [InlineData(10)]
    [InlineData(12)]
    [InlineData(15)]
    public void A_splined_prisms_end_moves(int count)
    {
        Edge outline = new Spline(Enumerable.Range(0, count).Select(i =>
        {
            double a = 2 * Math.PI * i / count, r = 20 + 3 * Math.Cos(2 * a) + 2 * Math.Cos(3 * a + 1);
            return new Point3D(r * Math.Cos(a), r * Math.Sin(a), 0);
        }), true).Edges()[0];
        Part prism = Extrude(FillOutline([outline]).Value, 10).Value;
        const int corners = 8000;
        Point3D[] polygon = [.. Enumerable.Range(0, corners).Select(i => outline.PositionAt((double)i / corners))];
        double area = Math.Abs(Enumerable.Range(0, corners).Sum(i => polygon[i].X * polygon[(i + 1) % corners].Y - polygon[i].Y * polygon[(i + 1) % corners].X) / 2);
        foreach (double distance in new[] { 2.0, -3 })
        {
            Result<Part> made = OffsetFaces(prism, [prism.Faces().MaxBy(f => f.Center().Z)!], distance);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(area * (10 + distance), made.Value.Volume, 1e-6 * area * 10);
        }
    }

    /// <summary>
    /// A hole's wall moved into a pin that stands free in it is refused, saying how far it can go, and soon: the proof that two
    /// faces are apart ran on without end when the last cell it was allowed was a clear one.
    /// </summary>
    [Theory(Timeout = 60000)]
    [InlineData(0.6, 0.1)]
    [InlineData(0.3, 0.4)]
    public async Task A_hole_moved_into_the_pin_in_it_is_refused_at_once(double pin, double fits)
    {
        Part holed = ((Part)new Box(6, 6, 6)).Subtract((Part)new Cylinder(0.7, 20)).Value;
        Part both = holed.Add(Placement.Translation(0, 0, 3) * (Part)new Cylinder(pin, 2)).Value;
        var wall = both.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder && f.Area > 20);
        var moved = await Task.Run(() => Kerf.Modeling.Operations.OffsetFaces(both, [wall], 0.5));
        Assert.Contains($"at {fits}, so the most that fits", moved.Error!.Message);
    }
}
