// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A face offset past a centre it curves about turns inside out, and OCCT built a solid from it that every check called valid
/// (decisions 2578 and 2581; Swarf's request 11): thickening refuses it, and an offset or wall that keeps such a face fails.
/// </summary>
public class OffsetLimitTests
{
    private static Face Round(Solid solid) => solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);

    private static Face Top(Solid solid) => solid.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));

    [Fact]
    public void A_cylinders_face_thickened_inwards_past_its_axis_is_refused_with_the_most_that_fits()
    {
        Face round = Round(Solid.Cylinder(5, 10).Value.Shape);
        // OCCT's own: 6 inwards made the tube of 4 inwards, valid and wrong
        Assert.Equal(Math.PI * (25 - 1) * 10, round.Thicken(-4).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(Math.PI * (25 - 0.001 * 0.001) * 10, round.Thicken(-4.999).Value.Shape.IntegrateVolume().Value, 1e-6);
        foreach (double past in new[] { -5, -5.001, -6, -10, -11 })
        {
            var thick = round.Thicken(past);
            Assert.False(thick.IsSuccess);
            Assert.Equal(OffsetDiagnostics.TooLarge, thick.Error!.Code);
            Assert.Contains("the most that fits is less than 5,", thick.Error.Message, StringComparison.Ordinal);
            Assert.True(thick.Error.Shapes.Single().IsSame(round));
            // And as a number (Swarf's request 14)
            Assert.True(thick.Error.TryGetValue(DiagnosticValue.Limit, out double most));
            Assert.Equal(5, most);
        }
        // Outwards it curves away from its axis
        Assert.Equal(Math.PI * (36 - 25) * 10, round.Thicken(1).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void Unchecked_thickening_is_left_to_OCCT()
    {
        Face round = Round(Solid.Cylinder(5, 10).Value.Shape);
        // As Kerf.Modeling asks, with no checks: OCCT's tube of 4 inwards
        var options = new OffsetOptions { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
        Assert.Equal(Math.PI * (25 - 1) * 10, round.Thicken(-6, options with { CheckResult = false }).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(OffsetDiagnostics.TooLarge, round.Thicken(-6, options).Error!.Code);
    }

    [Fact]
    public void A_hollow_cylinder_whose_wall_passes_its_axis_fails_carrying_what_was_made()
    {
        Solid cylinder = Solid.Cylinder(5, 10).Value.Shape;
        Assert.True(cylinder.Hollow([Top(cylinder)], -4.9).IsSuccess);
        foreach (double past in new[] { -6, -9 })
        {
            var hollow = cylinder.Hollow([Top(cylinder)], past);
            Assert.False(hollow.IsSuccess);
            Assert.Equal(OffsetDiagnostics.TooLarge, hollow.Error!.Code);
            Assert.StartsWith("The hollow solid is wrong: the cylindrical face of radius 5 was moved", hollow.Error.Message, StringComparison.Ordinal);
            Assert.True(hollow.TryGetInvalid(out _));
            // No size as a value: a face that closes up can rightly go in a solid's offset, so its radius isn't where the
            // operation stops working, only where this face turns inside out
            Assert.Empty(hollow.Error.Values);
        }
    }

    // A box 40 × 30 × 20 from the origin
    private static Solid Box(double z = 20) => Solid.Box(40, 30, z).Value;

    // The faces meet at limit, carried by the name given (DiagnosticValue.Limit or Bound) and not the other
    private static void Meet<T>(Result<T> made, double limit, double gap, bool opening, string name)
    {
        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.FacesMeet, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(name, out double most), made.Error.Message);
        Assert.Equal(limit, most, 9);
        Assert.Single(made.Error.Values);
        Assert.Equal(2, made.Error.Shapes.Length);
        // The two faces named are planes facing each other across the gap
        Face[] faces = [.. made.Error.Shapes.Select(s => s.As<Face>())];
        Point3D one = faces[0].CenterOfArea().Value, two = faces[1].CenterOfArea().Value;
        Assert.Equal(gap, Math.Max(Math.Abs(one.X - two.X), Math.Max(Math.Abs(one.Y - two.Y), Math.Abs(one.Z - two.Z))), 9);
        Assert.Contains(opening ? "reaches the opening" : "two faces facing each other", made.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_wall_as_thick_as_half_the_gap_between_two_faces_fails_naming_them()
    {
        // Swarf's request 14: hollowed by 16 with its top open, the box failed as kerf.invalid-result, "hollowed inwards it must hold less,
        // and its volume is 24000 from 24000", naming no face. The sides 30 apart meet at 15
        Solid box = Box();
        var thick = box.ThickSolid([Top(box)], -16);
        // Only a bound: the check of a wall can't see a cavity under a ten-thousandth of the volume, so 14.985 fails
        Meet(thick, 15, 30, opening: false, DiagnosticValue.Bound);
        Assert.Equal("The thick solid can't be made: moved inwards by 16, two faces facing each other 30 apart meet at 15, so no more than that "
                     + "can fit, and less may not either.", thick.Error!.Message);
        // Why it was refused follows: the kernel gave the box back, which is no longer a result (decision 3551), so no shape
        // is carried
        Assert.Equal(OffsetDiagnostics.Failed, thick.Diagnostics[1].Code);
        Assert.Contains("what was made was the input itself", thick.Diagnostics[1].Message, StringComparison.Ordinal);
        Assert.False(thick.TryGetInvalid(out _));
        Meet(box.Hollow([Top(box)], -16), 15, 30, opening: false, DiagnosticValue.Bound);
        Assert.True(box.Hollow([Top(box)], -14).IsSuccess);
    }

    [Fact]
    public void A_face_moved_to_the_opening_facing_it_fails_naming_both()
    {
        // 10 tall with its top open: the bottom reaches the opening at 10, before the sides meet at 15
        Solid box = Box(10);
        // A bound: a wall's check of volume can't see a cavity under a ten-thousandth of it, so just under may fail
        Meet(box.ThickSolid([Top(box)], -11), 10, 10, opening: true, DiagnosticValue.Bound);
        Assert.True(box.ThickSolid([Top(box)], -9).IsSuccess);
    }

    [Fact]
    public void A_solid_shrunk_until_its_faces_meet_fails_naming_them()
    {
        // It made nothing: "The offset couldn't be built: it made no shape."
        Solid box = Box();
        var shrunk = box.Offset(-11);
        // Every face flat, the box convex and holding a ball of radius 10 halfway between them: a limit, every smaller distance
        // leaving a solid
        Meet(shrunk, 10, 20, opening: false, DiagnosticValue.Limit);
        Assert.Equal("The offset's result can't be made: moved inwards by 11, two faces facing each other 20 apart meet at 10, so the most that "
                     + "fits is just under that.", shrunk.Error!.Message);
        Assert.Equal(OffsetDiagnostics.Failed, shrunk.Diagnostics[1].Code);
        Meet(box.ThickSolid([], -16), 10, 20, opening: false, DiagnosticValue.Limit);
        Assert.True(box.Offset(-9).IsSuccess);
        // Outwards nothing meets
        Assert.True(box.Offset(11).IsSuccess);
    }

    private static Face ConeSide(Solid solid) => solid.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is ConicalSurface);

    // As Kerf.Modeling thickens: mitred joins
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };

    // A section in a half-plane through the axis, (radius, height) going round it, turned a whole turn (Pappus)
    private static double Turned(params (double R, double Z)[] p)
    {
        double moment = 0;
        for (int i = 0; i < p.Length; i++)
        {
            var (a, b) = (p[i], p[(i + 1) % p.Length]);
            moment += (a.R * b.Z - b.R * a.Z) * (a.R + b.R) / 6;
        }
        return 2 * Math.PI * Math.Abs(moment);
    }

    [Fact]
    public void A_pointed_cones_side_thickened_outwards_across_its_tip_builds_its_sharp_tip()
    {
        // Swarf's request 68 (decision 2709): OCCT left the offset cone open past its own tip, a solid reaching the whole space
        // (a volume of 3.7e102), valid, with nothing said. Split in two along the cone, each half builds; together the offset
        // cone carried on to its own tip, 2 / sin(α) above the apex, α = atan(1/2)
        double s = Math.Sin(Math.Atan(0.5)), c = Math.Cos(Math.Atan(0.5));
        double sharp = Turned((0, 20), (10, 0), (10 + 2 * c, 2 * s), (0, 20 + 2 / s));
        Assert.Equal(1671.2766299215489, sharp, 9);
        Face side = ConeSide(Solid.Cone(10, 0, 20).Value.Shape);
        foreach (var options in new[] { Mitred, Mitred with { IntersectAllFaces = false } })
        {
            var thick = side.Thicken(2, options);
            Assert.True(thick.IsSuccess, thick.Error?.Message);
            Assert.Equal(sharp, thick.Value.Shape.IntegrateVolume().Value, 1e-6 * sharp);
            Assert.Equal(20 + 2 / s, thick.Value.Shape.Bounds(optimal: true).Value.Maximum.Z, 1e-5);
            // The face's history is carried back from its two halves to the face
            Assert.NotEmpty(thick.Value.History.Modified(side).Concat(thick.Value.History.Generated(side)));
        }
        // Its tip pointing down, the same solid upside down
        Assert.Equal(sharp, ConeSide(Solid.Cone(0, 10, 20).Value.Shape).Thicken(2, Mitred).Value.Shape.IntegrateVolume().Value, 1e-6 * sharp);
        // Round joins: the tip a sphere of radius 2 about the apex
        double rounded = Turned((0, 20), (10, 0), (10 + 2 * c, 2 * s), (2 * c, 20 + 2 * s)) + 2 * Math.PI / 3 * 8 * (1 - s);
        Assert.Equal(rounded, side.Thicken(2).Value.Shape.IntegrateVolume().Value, 1e-6 * rounded);
        // Unchecked, OCCT's own; on macOS the last digits leave its measure unconfirmed instead (2.2e267 out), said as a failure
        var asOcct = side.Thicken(2, Mitred with { CheckResult = false }).Value.Shape.IntegrateVolume();
        if (OperatingSystem.IsWindows() || asOcct.IsSuccess)
            Assert.True(asOcct.Value > 1e100);
    }

    [Fact]
    public void A_cone_whose_seam_isnt_where_its_parameters_start_builds_too()
    {
        // Made from the surface over u0 to u0 + 2π: whole, OCCT's thickening isn't valid ("Unorientable"), and is built in halves
        double s = Math.Sin(Math.Atan(0.5)), c = Math.Cos(Math.Atan(0.5));
        double sharp = Turned((0, 20), (10, 0), (10 + 2 * c, 2 * s), (0, 20 + 2 / s));
        var surface = new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(-Math.Atan(0.5)), 10);
        foreach (double u0 in new[] { Math.PI / 2, 1 })
        {
            Face face = Face.FromSurface(surface, (new Interval(u0, u0 + 2 * Math.PI), new Interval(0, Math.Sqrt(500)))).Value;
            var thick = face.Thicken(2, Mitred);
            Assert.True(thick.IsSuccess, thick.Error?.Message);
            Assert.Equal(sharp, thick.Value.Shape.IntegrateVolume().Value, 1e-6 * sharp);
        }
    }

    [Fact]
    public void A_half_cones_side_builds_its_sharp_tip_however_sharp()
    {
        double s = Math.Sin(Math.Atan(0.5)), c = Math.Cos(Math.Atan(0.5));
        double sharp = Turned((0, 20), (10, 0), (10 + 2 * c, 2 * s), (0, 20 + 2 / s)) / 2;
        Face half = ConeSide(Solid.Cone(10, 0, 20, Angle.FromRadians(Math.PI)).Value.Shape);
        Assert.Equal(sharp, half.Thicken(2, Mitred).Value.Shape.IntegrateVolume().Value, 1e-6 * sharp);
        // A needle's: its tip 1 / sin(α) = 2000 above the apex, past a fixed allowance of a thousand times the thickness
        double needle = 1 / Math.Sin(Math.Atan(0.005 / 10));
        var thin = ConeSide(Solid.Cone(0.005, 0, 10, Angle.FromRadians(Math.PI)).Value.Shape).Thicken(1, Mitred);
        Assert.True(thin.IsSuccess, thin.Error?.Message);
        Assert.Equal(10 + needle, thin.Value.Shape.Bounds(optimal: true).Value.Maximum.Z, 1e-4);
    }

    [Fact]
    public void A_thin_wedges_two_faces_build_their_mitre_however_long()
    {
        // The wedge's floor and its slope, 0.1 apart at one end and meeting at the other, sewn and thickened outwards by 0.05:
        // their offsets meet 100 beyond the edge, at x = 200.000025, two thousand times the thickness
        Solid wedge = Solid.Wedge(100, 0.1, 10, new WedgeOptions { TopLengthX = 0 }).Value.Shape;
        var big = wedge.AllFaces().OrderByDescending(f => f.IntegrateArea().Value).Take(2).ToList();
        Shell shell = Kerf.Healing.HealingOperations.Sew(big.Select(f => (Shape)f)).Value.Shape.AllShells().Single();
        var thick = shell.Thicken(0.05, Mitred);
        Assert.True(thick.IsSuccess, thick.Error?.Message);
        Assert.Equal(200.000025, thick.Value.Shape.Bounds(optimal: true).Value.Maximum.X, 1e-4);
        Assert.Equal(150.0000375, thick.Value.Shape.IntegrateVolume().Value, 1e-4);
    }
}
