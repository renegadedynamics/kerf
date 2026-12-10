using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using OffsetOperations = Kerf.Offsets.OffsetOperations;

/// <summary>
/// Offsets that left a face's offset out and returned a valid solid, quietly wrong (decision 2901): each now fails with
/// <c>offset.face-left-out</c>, naming what was left out, or with <c>offset.faces-meet</c> ahead of it where two flat faces
/// have met; and offsets where a face rightly goes still build.
/// </summary>
public class OffsetFaceLeftOutTests
{
    // A box 40 × 30 × 20 about the origin with a hole of radius 1.5 along x, its axis 4 below the middle
    private static Part Plate() => new Box(40, 30, 20) - Placement.Translation(0, 0, -4) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(1.5, 60);

    // A plate 100 × 20 × 5 with 50 fins on it, each 1 thick and 10 tall, 2 apart
    private static Part Fins()
    {
        Part part = Placement.Translation(0, 0, 2.5) * new Box(100, 20, 5);
        for (int i = 0; i < 50; i++)
            part += Placement.Translation(-49.5 + 2 * i, 0, 10) * new Box(1, 20, 10);
        return part;
    }

    private static bool LeftOut(Result<Part> made) => made.Diagnostics.Any(d => d.IsError && d.Code == OffsetDiagnostics.FaceLeftOut);

    [Fact]
    public void A_hole_that_swallows_the_part_fails_where_it_gave_the_box_without_it()
    {
        // Moved inwards by d the box shrinks to (40 - 2d) × (30 - 2d) × (20 - 2d) and the hole grows to 1.5 + d: material is
        // left only while the far corners of the box's section, 15 - d across and 14 - d above the axis, lie outside the hole,
        // (15 - d)² + (14 - d)² > (1.5 + d)², up to d ≈ 7.88. Short of that it is the shrunk box less the grown hole
        Part plate = Plate();
        foreach (double d in new[] { 7.0, 7.5, 7.85 })
        {
            Part expected = new Box(40 - 2 * d, 30 - 2 * d, 20 - 2 * d) - Placement.Translation(0, 0, -4) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(1.5 + d, 60);
            Assert.Equal(expected.Volume, Offset(plate, -d).Value.Volume, 1e-3 * Math.Max(expected.Volume, 1));
        }
        // Past it nothing is left. Kerf gave the box shrunk with no hole, without a word: 1344 at 8, a 22 × 12 × 2 box of 528
        // at 9
        Face hole = plate.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        foreach (double d in new[] { 7.9, 8, 9 })
        {
            var made = Offset(plate, -d);
            Assert.False(made.IsSuccess);
            Assert.Equal(OffsetDiagnostics.FaceLeftOut, made.Error!.Code);
            Assert.True(made.Error.Shapes.Single().IsSame(hole));
            Assert.Contains("from a cylindrical face of radius 1.5", made.Error.Message, StringComparison.Ordinal);
            Assert.EndsWith("so that face's offset was left out.", made.Error.Message, StringComparison.Ordinal);
            Assert.Empty(made.Error.Values);
        }
        // With mitred joins it gave 5460.69 at 8 and 7091.93 at 9, which a repair of the invalid shape made valid
        foreach (double d in new[] { 8.0, 9 })
            Assert.Equal(OffsetDiagnostics.FaceLeftOut, Offset(plate, -d, new ModelOffsetOptions { Join = JoinKind.Intersection }).Error!.Code);
        // Hollowed with its top open, the wall holds what lies within the thickness of every other face: it builds
        var top = plate.Faces().OrderBy(Axis3D.ZAxis).Last();
        Assert.True(Offset(plate, -8, new ModelOffsetOptions { Openings = [top] }).IsSuccess);
    }

    [Fact]
    public void Fins_that_should_vanish_with_the_plate_fail_where_slivers_were_left()
    {
        // Under a fin's middle, the nearest of the outside is the plate's bottom, z below, or the corner of the gap beside the
        // fin, 0.5 across and 5 - z down: the most material can hold is where z = √(0.25 + (5 - z)²), z = 2.525. Past that
        // nothing is left. At 2.6 Kerf gave 48 slivers of 88.3 between them, without a word
        Part fins = Fins();
        Assert.True(Offset(fins, -2.4).IsSuccess);
        var made = Offset(fins, -2.6);
        Assert.False(made.IsSuccess);
        Assert.True(LeftOut(made));
        // The fins' sides, 1 apart, met at 0.5, and say so first; the faces left out follow
        Assert.Equal(OffsetDiagnostics.FacesMeet, made.Error!.Code);
        Assert.True(made.Diagnostics.First(d => d.Code == OffsetDiagnostics.FaceLeftOut).Shapes.Length > 1);
        // The fins rightly go from 0.5 on, the plate shrunk and with a bump under each: they aren't said to be left out
        Assert.True(Offset(fins, -0.6).IsSuccess);
    }

    [Fact]
    public void A_pocket_or_a_boss_that_should_leave_nothing_fails()
    {
        // A pocket 10 × 10, 8 deep, from the top of a box 40 × 30 × 20: by 9 the box has shrunk to 22 × 12 × 2 about z = 0, and
        // the pocket grown by 9 (28 × 28, from z = -7 up) covers it all. Kerf gave the shrunk box, 528
        Part pocket = new Box(40, 30, 20) - Placement.Translation(0, 0, 6) * new Box(10, 10, 8);
        Assert.True(LeftOut(Offset(pocket, -9)));
        // A boss of radius 3 and height 5 on a box 40 × 30 × 10: by 5.1 the box alone has gone, and under the boss only points
        // at least 5.1 from the bottom, the boss's top and the rim it stands on are left, at most 0.876 above the bottom's
        // offset, about 1.7 in all. Kerf gave a lens of 32.86 reaching 4.9 up, inside the rim's round join
        Part boss = new Box(40, 30, 10) + Placement.Translation(0, 0, 7.5) * new Cylinder(3, 5);
        Assert.True(LeftOut(Offset(boss, -5.1)));
    }

    [Fact]
    public void A_pocket_and_a_boss_either_side_of_where_nothing_is_left()
    {
        // The pocket's box shrunk by d keeps its bottom corners, (±(20 - d), ±(15 - d), -10 + d), longest from the pocket grown by
        // d: they are 15 - d, 10 - d and 12 - d from the pocket's corner, so something is left while (15 - d)² + (10 - d)² +
        // (12 - d)² > d², up to d = (74 - √1724) / 4 = 8.1199. At 8.1 each corner keeps a sliver cut off by a sphere of radius
        // 8.1 about the pocket's corner, 8.1505 from it: nearly a tetrahedron, δ³ / (6·nx·ny·nz) with δ = 0.0505 and n =
        // (6.9, 1.9, 3.9) / 8.1505, 2.27e-4, a little more for the sphere's curve: about 9.1e-4 in four solids
        Part pocket = new Box(40, 30, 20) - Placement.Translation(0, 0, 6) * new Box(10, 10, 8);
        var under = Offset(pocket, -8.1);
        Assert.True(under.IsSuccess, under.Error?.Message);
        Assert.Equal(4, under.Value.Solids().Count);
        Assert.InRange(under.Value.Volume, 9.1e-4, 9.6e-4);
        // Just past it nothing is left; Kerf gave 1201.35 at 8.15
        Assert.True(LeftOut(Offset(pocket, -8.15)));
        // Under the boss the axis is furthest from the outside: z + 5 above the bottom and √(9 + (5 - z)²) from the rim it
        // stands on, equal at z = 0.45, so something is left up to d = 5.45. At 5.4 that is a lens from z = 0.4 to 0.51, at
        // most 0.172 across, about 0.0034; Kerf gives 39.5, the lens inside the rim's round join, so it is loud on both sides
        Part boss = new Box(40, 30, 10) + Placement.Translation(0, 0, 7.5) * new Cylinder(3, 5);
        Assert.True(LeftOut(Offset(boss, -5.4)));
        Assert.True(LeftOut(Offset(boss, -5.5)));
    }

    [Fact]
    public void Faces_that_rightly_go_still_build()
    {
        // A box rounded at 2 on every edge, shrunk by 3: the rounds close up and go, leaving a box 34 × 24 × 14
        Part box = new Box(40, 30, 20);
        Part rounded = Fillet(box, box.Edges(), 2).Value;
        Assert.Equal(34 * 24 * 14, Offset(rounded, -3).Value.Volume, 1e-3);
        // A hole grown over outwards closes at its radius
        Assert.True(Offset(Plate(), 1.4).IsSuccess);
    }

    [Fact]
    public void Faces_that_meet_name_the_pair_that_leaves_nothing_once_it_has_met()
    {
        // An L: its arm 2 high meets at 1, but by 11 the block 20 × 20 × 20 has gone too, and the pair 20 apart that holds the
        // whole L between it says so, with 10 as its bound, where the arm's pair was named
        Part l = new Box(40, 20, 2, align: Align.Minimum) + new Box(20, 20, 20, align: Align.Minimum);
        var made = Offset(l, -11);
        Assert.Equal(OffsetDiagnostics.FacesMeet, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Bound, out double bound));
        Assert.Equal(10, bound, 9);
        Assert.Contains("20 apart meet at 10", made.Error.Message, StringComparison.Ordinal);
        // At 1 the arm's pair is still the one met
        Assert.EndsWith("two faces facing each other 2 apart meet at 1.", Offset(l, -1).Error!.Message, StringComparison.Ordinal);
    }
}
