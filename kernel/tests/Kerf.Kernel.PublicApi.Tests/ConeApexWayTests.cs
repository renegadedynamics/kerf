// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Each face's offset at a cone's apex goes the way its own normal points (decision 2819). OCCT took a positive offset as away
/// from a cone's axis for every face, whatever its normal, so a cone's side whose normal points towards its axis (in a reversed
/// shell, a pointed hole) was offset the wrong way at its apex: with round joins the mitred solid, nothing said. Every shell
/// here is thickened forward and turned round (the same solid), with both joins, both ways, unmoved, moved, turned, placed by a
/// reflection and mirrored, against the exact figure: its meridian section offset in its plane and turned (Pappus).
/// </summary>
public class ConeApexWayTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly OffsetOptions Round = OffsetOptions.Default;

    private static readonly Transform3D Mirror = Transform3D.Mirror(new Frame3D(new Point3D(3, 0, 0), new Direction3D(1, 0.3, 0.2)));

    private static Shape Place(Shape shape, string how)
    {
        Transform3D turn = Transform3D.Translation(new Vector3D(-4, 5, 2)) * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), Angle.FromRadians(0.7));
        return how switch
        {
            "none" => shape,
            "moved" => shape.Moved(new Placement(Transform3D.Translation(new Vector3D(1, 2, 3)))),
            "turned" => shape.Moved(new Placement(turn)),
            "reflected" => shape.Moved(new Placement(Mirror)),
            "mirrored" => shape.Transformed(Mirror, copyGeometry: true).Value.Shape,
            _ => throw new ArgumentException(how, nameof(how)),
        };
    }

    // Cone(10, 0, 20) on a Cylinder(10, 10): a bullet
    private static Shape Bullet() =>
        BooleanOperations.Fuse([Solid.Cylinder(10, 10).Value.Shape],
                               [((Shape)Solid.Cone(10, 0, 20).Value.Shape).Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, 10))))]).Value.Shape;

    // A pointed cone's side (radius 10 at z = 0, apex at z = 20) from its surface over [u0, u0 + angle]
    private static Face ConeFace(double u0, double angle)
    {
        var surface = new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(-Math.Atan(0.5)), 10);
        return Face.FromSurface(surface, (new Interval(u0, u0 + angle), new Interval(0, Math.Sqrt(500)))).Value;
    }

    // Review 2's four shells and their exact thickenings: outwards with round joins (the section's offset with arcs at its
    // corners and about the apex), outwards mitred (its corners and the apex carried on), and inwards (either join, the
    // section convex). The bullet's base edge on the open shell is joined straight, by its strip
    private static (Shape Shell, double T, double OutRound, double OutMitred, double In) Row(string name) => name switch
    {
        "cone closed shell" => (Solid.Cone(10, 0, 20).Value.Shape.AllShells().Single(), 2, 2573.7749757650217, 2762.2411848023503, 1446.2737694575412),
        "bullet closed shell" => (Bullet().AllShells().Single(), 1, 1807.3097802218524, 1822.8491075175684, 1479.0246652041415),
        "bullet open shell" => (Shell.Create(Bullet().AllFaces().Where(f => !(f.TryGetSurface(out Surface? s) && s is PlaneSurface))), 1,
                                1441.708097755033, 1442.7163964332026, 1224.5556602633685),
        "two half cones sewn" => (HealingOperations.Sew([(Shape)ConeFace(0, Math.PI), (Shape)ConeFace(Math.PI, Math.PI)]).Value.Shape.AllShells().Single(), 2,
                                  1665.552383601364, 1671.2766299215489, 1168.6218053471819),
        _ => throw new ArgumentException(name, nameof(name)),
    };

    public static TheoryData<string, string> Rows()
    {
        var data = new TheoryData<string, string>();
        foreach (string row in new[] { "cone closed shell", "bullet closed shell", "bullet open shell", "two half cones sewn" })
        {
            foreach (string place in new[] { "none", "moved", "turned", "reflected", "mirrored" })
            {
                data.Add(row, place);
            }
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(Rows))]
    public void A_shell_with_a_cones_apex_is_thickened_exactly_forward_and_turned_round(string row, string place)
    {
        var (given, t, outRound, outMitred, inwards) = Row(row);
        Shape shell = Place(given, place);
        // Which way a positive thickness goes: outwards for a solid's own shell; the sewn halves face the way sewing left them
        int outward = OutwardOf(given.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is ConicalSurface));
        foreach (var (form, shape, sign) in new[] { ("forward", shell, outward), ("turned round", shell.Reversed(), -outward) })
        {
            // Outwards: review 2 found the turned-round shells' round joins giving the mitred solid, nothing said, and the bullet's
            // refused before this branch (offset.bad-normals) and silent after it
            Exactly(outRound, shape.Thicken(sign * t, Round), $"{row} {place} {form} out round");
            Exactly(outMitred, shape.Thicken(sign * t, Mitred), $"{row} {place} {form} out mitred");
            Exactly(inwards, shape.Thicken(-sign * t, Mitred), $"{row} {place} {form} in mitred");
            var inRound = shape.Thicken(-sign * t, Round);
            if (row == "two half cones sewn")
            {
                Exactly(inwards, inRound, $"{row} {place} {form} in round");
            }
            else
            {
                // A shell with more than the cone's side, thickened inwards with round joins, isn't built (a compound: OCCT's
                // offset, as before this branch, forward and turned round alike); it is loud, and the mitred one is exact
                Assert.False(inRound.IsSuccess, $"{row} {place} {form} in round: pin the new outcome");
                Assert.Equal(OffsetDiagnostics.Failed, inRound.Error!.Code);
            }
        }
    }

    // +1 if a positive thickness of the face goes away from its cone's axis, by the face's own normal at its middle
    private static int OutwardOf(Face face)
    {
        var surface = face.ToSurface().Value;
        var (u, v) = surface.Bounds;
        double um = (u.Minimum + u.Maximum) / 2, vm = (v.Minimum + v.Maximum) / 2;
        Point3D p = surface.Evaluate(um, vm);
        Assert.True(surface.TryGetCone(out Cone3D cone));
        var axis = new Vector3D(cone.Axis.Direction);
        var from = new Vector3D(cone.Axis.Origin, p);
        return new Vector3D(surface.Normal(um, vm)).Dot(from - axis * from.Dot(axis)) > 0 ? 1 : -1;
    }

    // Exact, or not a success: a failure or a warning-free result of another size is what can't happen
    private static void NeverWrong(double expected, Result<ShapeWithHistory<Solid>> made, string what)
    {
        if (made.TryGetValue(out ShapeWithHistory<Solid>? built) && !made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.JoinChanged))
        {
            Assert.Equal(expected, built.Shape.IntegrateVolume().Value, 1e-7 * expected);
        }
        else
        {
            Assert.True(made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.JoinChanged) || !made.IsSuccess, what);
        }
    }

    private static void Exactly(double expected, Result<ShapeWithHistory<Solid>> made, string what)
    {
        Assert.True(made.IsSuccess, $"{what}: {made.Error?.Code} {made.Error?.Message}");
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged);
        Assert.Equal(expected, made.Value.Shape.IntegrateVolume().Value, 1e-7 * expected);
    }

    [Fact]
    public void A_solid_cone_turned_inside_out_is_offset_as_its_normals_point()
    {
        // Review 2: offset +1 with round joins gave -1234.09, the round tip's figure for the wrong way, nothing said. Its normals
        // point into the cone, so +1 shrinks it: the cone offset -1, inside out (decision 2819)
        Shape cone = Solid.Cone(10, 0, 20).Value.Shape;
        double inwards = Math.PI / 12 * Math.Pow(19 - Math.Sqrt(5), 3);
        foreach (var options in new[] { Mitred, Round })
        {
            var made = cone.Reversed().Offset(1, options);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(-inwards, made.Value.Shape.IntegrateVolume().Value, 1e-7 * inwards);
        }
    }

    // A Cylinder(10, 10) with a blind hole of radius 2 on its axis, 5 deep, ending in a 118° drill point. The hole's cone faces
    // its axis inside a solid: the same cause. Exact: the whole meridian section (both sides of the axis) offset in its plane,
    // with arcs where it opens, and turned
    private static Solid Drilled()
    {
        double tip = 2 / Math.Tan(59 * Math.PI / 180);
        Shape point = ((Shape)Solid.Cone(0, 2, tip).Value.Shape).Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, 5 - tip))));
        Shape drill = BooleanOperations.Fuse([((Shape)Solid.Cylinder(2, 6).Value.Shape).Moved(new Placement(Transform3D.Translation(new Vector3D(0, 0, 5))))], [point]).Value.Shape;
        return BooleanOperations.Cut([Solid.Cylinder(10, 10).Value.Shape], [drill]).Value.Shape.AllSolids().Single();
    }

    [Theory]
    [InlineData(0.3, 3480.5224104128556, 3483.220483297875)]
    [InlineData(-0.3, 2690.0491415050656, 2689.983143416159)]
    [InlineData(1.0, 4513.1795590283755, 4543.89118492554)]
    [InlineData(-1.0, 1890.620810493808, 1889.668921805836)]
    public void A_solid_with_a_pointed_hole_is_offset_exactly_or_refused(double distance, double round, double mitred)
    {
        // Round joins outwards from the hole's apex (the solid shrinking, the hole growing): a sphere about the apex, faced into
        // the hole, exact. Before, the hole's cone was taken as offset away from its axis when the solid grew: +0.3 gave
        // 3480.52174, nothing said. Where the offset cone is cut at its own apex instead (the solid growing, or mitred), OCCT's
        // offset of a hole whose cone's reference radius is at its apex fails: loud (found, not fixed)
        Solid drilled = Drilled();
        Assert.Equal(3073.727042367148, drilled.IntegrateVolume().Value, 1e-7 * 3073);
        foreach (string place in new[] { "none", "moved", "reflected" })
        {
            Shape shape = Place(drilled, place);
            foreach (var (options, exact) in new[] { (Round, round), (Mitred, mitred) })
            {
                var made = shape.Offset(distance, options);
                if (distance < 0 && options == Round)
                {
                    Assert.True(made.IsSuccess, $"{place} {distance}: {made.Error?.Message}");
                    Assert.Equal(exact, made.Value.Shape.IntegrateVolume().Value, 1e-7 * exact);
                }
                else
                {
                    NeverWrong(exact, made.Map(static b => new ShapeWithHistory<Solid>((Solid)b.Shape.AllSolids().Single(), b.History)), $"{place} {distance}");
                }
            }
        }
    }

    [Fact]
    public void A_cone_made_as_a_surface_of_revolution_is_offset_as_its_normals_point()
    {
        // A cone as a line turned about its axis: its offset is an offset surface, whose apex OCCT also handled by the sign of the
        // whole offset. Thickened 0.5 towards its axis with round joins it gave 335.6775 (exact 335.7669, nothing said); it now
        // fails loudly (OCCT's cut at the offset's apex, as with mitred joins, before this branch too). Away from its axis with
        // round joins it failed (engine.not-done) and now builds (367.0934189623 for the cone, to 1e-8)
        var line = new LineCurve3D(new Point3D(0, 0, 20), new Direction3D(10, 0, -20));
        var revolution = new RevolutionSurface(new TrimmedCurve3D(line, 0, Math.Sqrt(500)), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        Face face = Face.FromSurface(revolution, (new Interval(0, 2 * Math.PI), new Interval(0, Math.Sqrt(500)))).Value;
        Assert.Equal(-1, OutwardOf2(face));
        foreach (var (shape, sign) in new[] { (face, 1), ((Face)face.Reversed(), -1) })
        {
            var outwards = shape.Thicken(-sign * 0.5, Round);
            Assert.True(outwards.IsSuccess, outwards.Error?.Message);
            Assert.Equal(367.09341896226715, outwards.Value.Shape.IntegrateVolume().Value, 1e-7 * 367);
            var inwards = shape.Thicken(sign * 0.5, Round);
            NeverWrong(335.7669337751218, inwards, "inwards round");
        }
    }

    // As OutwardOf, for a surface of revolution about z
    private static int OutwardOf2(Face face)
    {
        var surface = face.ToSurface().Value;
        var (u, v) = surface.Bounds;
        double um = (u.Minimum + u.Maximum) / 2, vm = (v.Minimum + v.Maximum) / 2;
        Point3D p = surface.Evaluate(um, vm);
        return new Vector3D(surface.Normal(um, vm)).Dot(new Vector3D(p.X, p.Y, 0)) > 0 ? 1 : -1;
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(1.0)]
    [InlineData(-2.0)]
    [InlineData(5.0)]
    public void A_turn_a_hair_short_of_whole_is_thickened_as_part_of_a_turn(double u0)
    {
        // 2π − 5e-7 has two edges of its own, not a seam: part of a turn, split through its middle (and, where that fails, a
        // quarter turn from its start). It was read as whole by its parameters, and failed outwards mitred at some starts (review 2)
        double angle = 2 * Math.PI - 5e-7, share = angle / (2 * Math.PI);
        Face face = ConeFace(u0, angle);
        int outward = OutwardOf(face);
        double s = 1 / Math.Sqrt(5), c = 2 / Math.Sqrt(5);
        double inwards = share * Turned((0, 20), (10, 0), (10 - 2 * c, -2 * s), (0, 20 - 2 / s));
        Exactly(inwards, face.Thicken(-outward * 2, Mitred), "in mitred");
        Exactly(inwards, face.Thicken(-outward * 2, Round), "in round");
        // Outwards mitred: exact, or refused (its two edges' strips lie 5e-6 apart at the rim, which some starts can't make)
        var outwards = face.Thicken(outward * 2, Mitred);
        double exact = share * Turned((0, 20), (10, 0), (10 + 2 * c, 2 * s), (0, 20 + 2 / s));
        NeverWrong(exact, outwards, "out mitred");
    }

    [Theory]
    [InlineData(0.0)]
    [InlineData(5.0)]
    public void A_sharp_cones_turn_a_hair_short_of_whole_builds_inwards_near_its_limit(double u0)
    {
        // A sharp cone (radius 1, height 20), 2π − 5e-7, thickened inwards by 0.97 of its wide end's limit: split through its
        // middle it fails, and a quarter turn from its start (as when it was read as whole) it builds exactly
        double r = 1, h = 20, l = Math.Sqrt(r * r + h * h), s = r / l, c = h / l;
        var surface = new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromRadians(-Math.Atan(r / h)), r);
        double angle = 2 * Math.PI - 5e-7;
        Face face = Face.FromSurface(surface, (new Interval(u0, u0 + angle), new Interval(0, l))).Value;
        int outward = OutwardOf(face);
        double t = 0.97 * r / c;
        double exact = angle / (2 * Math.PI) * Turned((0, h), (r, 0), (r - t * c, -t * s), (0, h - t / s));
        Exactly(exact, face.Thicken(-outward * t, Mitred), "in mitred");
        Exactly(exact, face.Thicken(-outward * t, Round), "in round");
    }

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
}
