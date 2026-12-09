// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A moved or turned cone, hemisphere or sphere is offset and thickened as it is where it was made (decision 2817): OCCT's
/// offset read a face's surface unplaced in its check of the input, refusing them (<c>offset.bad-normals</c>), and, past that,
/// put a moved cone's offset apex where the unmoved cone's is and tilted the round join's sphere at a tilted cone's tip, both
/// valid solids of the wrong volume. A face placed by a reflection is refused. A pointed cone's side thickened towards its axis
/// is built in halves (decision 2818). Every figure is the exact one: Pappus for what turns about an axis, Steiner's formula
/// for a convex solid offset with round joins.
/// </summary>
public class MovedOffsetTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly OffsetOptions Round = OffsetOptions.Default;

    private static readonly double S = 1 / Math.Sqrt(5), C = 2 / Math.Sqrt(5), Alpha = Math.Atan(0.5), Slant = Math.Sqrt(500);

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

    // Where the shape is put: by its placement (a location) or with its geometry moved
    public static TheoryData<string> Places => ["moved", "turned", "tilted", "turned-geometry", "mirrored-geometry-turned"];

    private static Shape Place(Shape shape, string how)
    {
        Transform3D turn = Transform3D.Translation(new Vector3D(-4, 5, 2)) * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), Angle.FromRadians(0.7));
        return how switch
        {
            "none" => shape,
            "moved" => shape.Moved(new Placement(Transform3D.Translation(new Vector3D(1, 2, 3)))),
            "turned" => shape.Moved(new Placement(turn)),
            "tilted" => shape.Moved(new Placement(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), Angle.FromRadians(0.7)))),
            "turned-geometry" => shape.Transformed(turn, copyGeometry: true).Value.Shape,
            "mirrored-geometry-turned" => shape.Mirrored(new Frame3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 0))).Value.Shape.Moved(new Placement(turn)),
            _ => throw new ArgumentException(how, nameof(how)),
        };
    }

    private static Face Of<TSurface>(Shape shape) where TSurface : Surface => shape.AllFaces().First(f => f.TryGetSurface(out Surface? s) && s is TSurface);

    private static void Exactly(double expected, Result<ShapeWithHistory<Solid>> made, string what) => Exactly(expected, made.Map(b => new ShapeWithHistory<Shape>(b.Shape, b.History)), what);

    private static void Exactly(double expected, Result<ShapeWithHistory<Shape>> made, string what)
    {
        Assert.True(made.IsSuccess, $"{what}: {made.Error?.Code} {made.Error?.Message}");
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == OffsetDiagnostics.JoinChanged);
        // Signed: a solid inside out has a negative volume
        Assert.Equal(expected, made.Value.Shape.IntegrateVolume().Value, 1e-7 * expected);
    }

    [Theory]
    [MemberData(nameof(Places))]
    public void A_pointed_cone_moved_is_offset_and_thickened_exactly(string place)
    {
        Shape cone = Place(Solid.Cone(10, 0, 20).Value.Shape, place);
        Face side = Of<ConicalSurface>(cone);
        // The side outwards: mitred, the offset cone carried on to its own tip (built in halves, decision 2709); round, a sphere
        // of the thickness about the apex
        Exactly(Turned((0, 20), (10, 0), (10 + 2 * C, 2 * S), (0, 20 + 2 / S)), side.Thicken(2, Mitred), "side +2 mitred");
        Exactly(Turned((0, 20), (10, 0), (10 + 2 * C, 2 * S), (2 * C, 20 + 2 * S)) + 2 * Math.PI / 3 * 8 * (1 - S), side.Thicken(2, Round), "side +2 round");
        // Inwards, either join: the cone carried down its axis 2 / sin(α) (decision 2818)
        double inwards = Turned((0, 20), (10, 0), (10 - 2 * C, -2 * S), (0, 20 - 2 / S));
        Exactly(inwards, side.Thicken(-2, Mitred), "side -2 mitred");
        Exactly(inwards, side.Thicken(-2, Round), "side -2 round");
        // Reversed, the other way round: the same solids. Round joins at the apex of a reversed side gave the mitred solid
        // outwards, and nothing inwards (review 1, decision 2818)
        var reversed = (Face)side.Reversed();
        Exactly(inwards, reversed.Thicken(2, Mitred), "reversed side +2 mitred");
        Exactly(inwards, reversed.Thicken(2, Round), "reversed side +2 round");
        Exactly(Turned((0, 20), (10, 0), (10 + 2 * C, 2 * S), (0, 20 + 2 / S)), reversed.Thicken(-2, Mitred), "reversed side -2 mitred");
        Exactly(Turned((0, 20), (10, 0), (10 + 2 * C, 2 * S), (2 * C, 20 + 2 * S)) + 2 * Math.PI / 3 * 8 * (1 - S), reversed.Thicken(-2, Round), "reversed side -2 round");
        // The solid offset: mitred the cone grown to its base's plane moved down; round by Steiner's formula, its area, its
        // integral of mean curvature (the side's and the rim's) and a whole sphere
        double volume = 2000 * Math.PI / 3, area = Math.PI * 10 * Slant + 100 * Math.PI;
        double meanCurvature = Math.PI * C * Slant + 10 * Math.PI * (Math.PI / 2 + Alpha);
        Exactly(Math.PI / 12 * Math.Pow(21 + 1 / S, 3), cone.Offset(1, Mitred), "solid +1 mitred");
        Exactly(volume + area + meanCurvature + 4 * Math.PI / 3, cone.Offset(1, Round), "solid +1 round");
        Exactly(Math.PI / 12 * Math.Pow(19 - 1 / S, 3), cone.Offset(-1, Mitred), "solid -1 mitred");
        // Inwards round joins fail at the apex for a cone placed anywhere but where it was made (a compound, no solid), and are
        // made again mitred, which inwards past a convex edge is the same solid, and said (decision 1938)
        var round = cone.Offset(-1, Round);
        Assert.True(round.IsSuccess, round.Error?.Message);
        Assert.Equal(Math.PI / 12 * Math.Pow(19 - 1 / S, 3), round.Value.Shape.IntegrateVolume().Value, 1e-7 * 1233);
        // Its shell thickened, mitred, both ways
        Shell shell = cone.AllShells().Single();
        Exactly(Math.PI / 12 * Math.Pow(22 + 2 / S, 3) - volume, shell.Thicken(2, Mitred), "shell +2 mitred");
        Exactly(volume - Math.PI / 12 * Math.Pow(18 - 2 / S, 3), shell.Thicken(-2, Mitred), "shell -2 mitred");
        Exactly(area * 2 + meanCurvature * 4 + 4 * Math.PI / 3 * 8, shell.Thicken(2, Round), "shell +2 round");
    }

    [Theory]
    [MemberData(nameof(Places))]
    public void A_hemisphere_and_a_sphere_moved_are_offset_and_thickened_exactly(string place)
    {
        Shape hemisphere = Place(Solid.Sphere(5, new SphereOptions { MinLatitude = Angle.FromRadians(0) }).Value.Shape, place);
        Shape sphere = Place(Solid.Sphere(5).Value.Shape, place);
        foreach (var options in new[] { Mitred, Round })
        {
            Exactly(2 * Math.PI / 3 * (343 - 125), Of<SphericalSurface>(hemisphere).Thicken(2, options), "hemisphere +2");
            Exactly(2 * Math.PI / 3 * (125 - 27), Of<SphericalSurface>(hemisphere).Thicken(-2, options), "hemisphere -2");
            Exactly(4 * Math.PI / 3 * (343 - 125), Of<SphericalSurface>(sphere).Thicken(2, options), "sphere +2");
            Exactly(4 * Math.PI / 3 * (125 - 27), Of<SphericalSurface>(sphere).Thicken(-2, options), "sphere -2");
            Exactly(4 * Math.PI / 3 * 216, sphere.Offset(1, options), "sphere solid +1");
            Exactly(4 * Math.PI / 3 * 64, sphere.Offset(-1, options), "sphere solid -1");
            // Inwards the flat face moves up and the sphere shrinks, either join
            Exactly(27 * Math.PI, hemisphere.Offset(-1, options), "hemisphere solid -1");
        }
        // Outwards, mitred: the hemisphere of radius 6 carried on straight down to the flat face's plane moved down by 1, a band
        // of radius 6 and height 1 (decision 2893, the owner's decision 9: OCCT carried the sphere on round itself,
        // pi (252 - 217 / 3)); round, by Steiner's formula
        Exactly(2 * Math.PI / 3 * 216 + Math.PI * 36, hemisphere.Offset(1, Mitred), "hemisphere solid +1 mitred");
        Exactly(250 * Math.PI / 3 + 75 * Math.PI + 10 * Math.PI + 2.5 * Math.PI * Math.PI + 4 * Math.PI / 3, hemisphere.Offset(1, Round), "hemisphere solid +1 round");
    }

    // Placements that mirror, which Moved allows unless told to throw
    public static TheoryData<string> Reflections => ["mirror", "mirror-moved", "turned-mirror-turned"];

    private static Transform3D Reflection(string how)
    {
        Transform3D mirror = Transform3D.Mirror(new Frame3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 0)));
        Transform3D turn = Transform3D.Translation(new Vector3D(-4, 5, 2)) * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), Angle.FromRadians(0.7));
        return how switch
        {
            "mirror" => mirror,
            "mirror-moved" => Transform3D.Translation(new Vector3D(1, 2, 3)) * mirror,
            "turned-mirror-turned" => turn * mirror * turn,
            _ => throw new ArgumentException(how, nameof(how)),
        };
    }

    [Theory]
    [MemberData(nameof(Reflections))]
    public void A_shape_placed_by_a_reflection_is_offset_as_its_mirror_image(string how)
    {
        // Kerf reads a solid placed by a reflection inside out (its volume is negative), and OCCT's offset gave such solids
        // inside out (-2.3e102) or wrong; the branch first refused them. Each offset takes the shape as Transformed with
        // copyGeometry (Mirrored) makes it, and answers for the shape's own faces (review 1)
        Transform3D t = Reflection(how);
        Solid cone = Solid.Cone(10, 0, 20).Value.Shape;
        Shape reflected = ((Shape)cone).Moved(new Placement(t));
        Shape mirrored = ((Shape)cone).Transformed(t, copyGeometry: true).Value.Shape;
        Assert.True(reflected.IntegrateVolume().Value < 0);
        double volume = 2000 * Math.PI / 3, area = Math.PI * 10 * Slant + 100 * Math.PI;
        double meanCurvature = Math.PI * C * Slant + 10 * Math.PI * (Math.PI / 2 + Alpha);
        Exactly(Math.PI / 12 * Math.Pow(21 + 1 / S, 3), reflected.Offset(1, Mitred), "solid +1 mitred");
        Exactly(volume + area + meanCurvature + 4 * Math.PI / 3, reflected.Offset(1, Round), "solid +1 round");
        Exactly(Math.PI / 12 * Math.Pow(19 - 1 / S, 3), reflected.Offset(-1, Mitred), "solid -1 mitred");
        Shell shell = reflected.AllShells().Single();
        Exactly(Math.PI / 12 * Math.Pow(22 + 2 / S, 3) - volume, shell.Thicken(2, Mitred), "shell +2 mitred");
        Exactly(volume - Math.PI / 12 * Math.Pow(18 - 2 / S, 3), shell.Thicken(-2, Mitred), "shell -2 mitred");
        Face basePlane = Of<PlaneSurface>(reflected), mirroredBase = Of<PlaneSurface>(mirrored);
        // Opened at its base and hollowed: as its mirror image is, which with round joins is made mitred (decision 1938), said
        foreach (var options in new[] { Mitred, Round })
        {
            AsMirrored(mirrored.ThickSolid([mirroredBase], -1, options), reflected.ThickSolid([basePlane], -1, options));
            AsMirrored(((Solid)mirrored).Hollow([mirroredBase], -1, options).Map(b => new ShapeWithHistory<Shape>(b.Shape, b.History)),
                       ((Solid)reflected).Hollow([basePlane], -1, options).Map(b => new ShapeWithHistory<Shape>(b.Shape, b.History)));
        }
        // Its history answers for the reflected shape's own faces
        var offset = reflected.Offset(-1, Mitred).Value;
        Assert.All(reflected.AllFaces(), f => Assert.NotEmpty(offset.History.Modified(f).Concat(offset.History.Generated(f))));
        // ... as the mirror image's answers for its own, sub-shape for sub-shape, naming only shapes in the result. The mirror
        // step recorded each face as modified into its copy, which an offset doesn't keep, so every face of a reflected box
        // offset named a face the result didn't hold (review 2)
        Shape box = ((Shape)Solid.Box(10, 20, 30).Value.Shape).Moved(new Placement(t));
        Shape boxMirrored = ((Shape)Solid.Box(10, 20, 30).Value.Shape).Transformed(t, copyGeometry: true).Value.Shape;
        foreach (var options in new[] { Mitred, Round })
        {
            SameHistory(box, box.Offset(1, options).Value, boxMirrored, boxMirrored.Offset(1, options).Value);
            SameHistory(reflected, reflected.Offset(1, options).Value, mirrored, mirrored.Offset(1, options).Value);
            SameHistory(box, box.ThickSolid([box.AllFaces()[0]], -1, options).Value, boxMirrored,
                        boxMirrored.ThickSolid([boxMirrored.AllFaces()[0]], -1, options).Value);
        }
        // A face alone placed by a reflection is the face mirrored alone, whose normal is the mirror image's turned round (a
        // face's own normal has no material to follow): its side thickens towards the axis with a positive thickness
        Face side = Of<ConicalSurface>(reflected);
        Face sideMirrored = (Face)((Shape)Of<ConicalSurface>(cone)).Transformed(t, copyGeometry: true).Value.Shape;
        double inwards = Turned((0, 20), (10, 0), (10 - 2 * C, -2 * S), (0, 20 - 2 / S));
        Exactly(inwards, side.Thicken(2, Mitred), "side +2 mitred");
        Exactly(inwards, sideMirrored.Thicken(2, Mitred), "face mirrored +2 mitred");
        Exactly(Turned((0, 20), (10, 0), (10 + 2 * C, 2 * S), (0, 20 + 2 / S)), side.Thicken(-2, Mitred), "side -2 mitred");
        // A refusal names the shape's own face
        var past = side.Thicken(12, Mitred);
        Assert.Equal(OffsetDiagnostics.TooLarge, past.Error!.Code);
        Assert.True(past.Error.Shapes.Single().IsSame(side));
        // A compound of it, as the compound of its mirror image (which offsets to a shell, refused, as OCCT makes it)
        var compoundMirrored = Compound.Create([mirrored]).Offset(-1, Mitred);
        var compoundReflected = Compound.Create([reflected]).Offset(-1, Mitred);
        Assert.Equal(compoundMirrored.Diagnostics.Select(d => d.Code), compoundReflected.Diagnostics.Select(d => d.Code));
        Assert.True(compoundMirrored.TryGetInvalid(out var made));
        Assert.True(compoundReflected.TryGetInvalid(out var madeReflected));
        Assert.Equal(made.Shape.IntegrateVolume().Value, madeReflected.Shape.IntegrateVolume().Value, 1e-7 * 1233);
    }

    // Each vertex, edge and face of the reflected shape and the one of its mirror image in the same place became the same: what
    // it was modified into, or itself where the result holds it as it was, and what it generated, compared by where they are;
    // and everything the history names is in the result
    private static void SameHistory(Shape reflected, ShapeWithHistory<Shape> made, Shape mirrored, ShapeWithHistory<Shape> madeMirrored)
    {
        Shape[] Subs(Shape s) => [.. s.AllFaces().Select(static f => (Shape)f), .. s.AllEdges().Select(static e => (Shape)e), .. s.AllVertices().Select(static v => (Shape)v)];
        Shape[] mine = Subs(reflected), theirs = Subs(mirrored), held = Subs(made.Shape);
        bool In(Shape x) => held.Any(h => h.IsSame(x));
        IEnumerable<Shape> Image(ShapeHistory history, Shape x, Func<Shape, bool> kept) => history.Modified(x) is { Count: > 0 } modified ? modified : kept(x) ? [x] : [];
        Shape[] heldMirrored = Subs(madeMirrored.Shape);
        foreach (Shape x in mine)
        {
            Shape y = theirs.Where(z => z.Type == x.Type && (z.Type != ShapeKind.Edge || ((Edge)z).IsDegenerate == ((Edge)x).IsDegenerate))
                            .MinBy(z => Centre(z).DistanceTo(Centre(x)))!;
            Assert.All(made.History.Modified(x).Concat(made.History.Generated(x)), r => Assert.True(In(r), $"{x.Type}: names a shape not in the result"));
            Assert.Equal(Places(Image(madeMirrored.History, y, z => heldMirrored.Any(h => h.IsSame(z)))), Places(Image(made.History, x, In)));
            Assert.Equal(Places(madeMirrored.History.Generated(y)), Places(made.History.Generated(x)));
        }

        static Point3D Centre(Shape s)
        {
            BoundingBox b = s.Bounds(optimal: false).Value;
            return new Point3D((b.Minimum.X + b.Maximum.X) / 2, (b.Minimum.Y + b.Maximum.Y) / 2, (b.Minimum.Z + b.Maximum.Z) / 2);
        }

        static string[] Places(IEnumerable<Shape> shapes) =>
            [.. shapes.Select(Centre).Select(static p => FormattableString.Invariant($"{p.X:F6} {p.Y:F6} {p.Z:F6}")).Order(StringComparer.Ordinal)];
    }

    private static void AsMirrored(Result<ShapeWithHistory<Shape>> mirrored, Result<ShapeWithHistory<Shape>> reflected)
    {
        Assert.True(reflected.IsSuccess, reflected.Error?.Message);
        double volume = mirrored.Value.Shape.IntegrateVolume().Value;
        Assert.True(volume > 0);
        Assert.Equal(volume, reflected.Value.Shape.IntegrateVolume().Value, 1e-9 * volume);
        Assert.Equal(mirrored.Diagnostics.Select(d => d.Code), reflected.Diagnostics.Select(d => d.Code));
    }

    [Fact]
    public void A_face_placed_by_a_reflection_inside_a_shell_is_refused_naming_it()
    {
        // Applying a face's own reflection to its geometry alone would part it from its neighbours, so such a shell is refused
        Shape reflected = ((Shape)Solid.Cone(10, 0, 20).Value.Shape).Moved(new Placement(Reflection("mirror")));
        Shell shell = Shell.Create(reflected.AllFaces());
        var made = shell.Thicken(1, Mitred);
        Assert.False(made.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidInput, made.Error!.Code);
        Assert.Contains("placed by a reflection inside the shape", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains(made.Error.Shapes.Single(), shell.AllFaces().Select(f => (Shape)f), ShapeComparer.Same);
        // One solid placed by a reflection put in a compound twice: mirrored part by part, it would come apart into two copies.
        // Said as that, not as a face placed by a reflection inside a shell (review 2)
        Shape solid = ((Shape)Solid.Box(10, 10, 10).Value.Shape).Moved(new Placement(Reflection("mirror")));
        var twice = ((Shape)Compound.Create([solid, solid])).Offset(1, Mitred);
        Assert.Equal(DiagnosticCode.InvalidInput, twice.Error!.Code);
        Assert.Contains("placed by a reflection is in it more than once", twice.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_pointed_cones_side_thickened_inwards_is_built_in_halves_up_to_its_wide_end()
    {
        // Decision 2582 refused it outright; split in two halves along the cone, as outwards (decision 2709), it builds exactly
        Face side = Of<ConicalSurface>(Solid.Cone(10, 0, 20).Value.Shape);
        Assert.Equal(1168.6218053, Turned((0, 20), (10, 0), (10 - 2 * C, -2 * S), (0, 20 - 2 / S)), 7);
        Assert.Equal(335.7669338, Turned((0, 20), (10, 0), (10 - 0.5 * C, -0.5 * S), (0, 20 - 0.5 / S)), 7);
        // The rim's normal meets the axis 10 / cos(α) away: up to it the halves build, past it the offset is inside out
        double wide = 10 / C;
        // At the limit itself, given to the digits it is printed with or exactly, it builds: at it the rim's offset closes to a
        // point on the axis, which the halves couldn't make (offset.cone-apex, review 2), so it is built a tenth of the face's
        // tolerance under it, the same solid to within that tolerance (decision 2818)
        foreach (double t in new[] { 0.5, 2, 5, 11, wide - 1e-6, 11.1803398875, wide, wide + 5e-8 })
        {
            foreach (var options in new[] { Mitred, Round })
            {
                var thick = side.Thicken(-t, options);
                Exactly(Turned((0, 20), (10, 0), (10 - t * C, -t * S), (0, 20 - t / S)), thick, $"-{t}");
                // The face answers for its halves
                Assert.NotEmpty(thick.Value.History.Modified(side).Concat(thick.Value.History.Generated(side)));
            }
        }
        foreach (double t in new[] { wide + 1e-3, 11.5, 12, 30 })
        {
            var past = side.Thicken(-t, Mitred);
            Assert.False(past.IsSuccess);
            Assert.Equal(OffsetDiagnostics.TooLarge, past.Error!.Code);
            Assert.Contains("the most that fits is 11.1803398875, where its wide end closes to a point on its axis.", past.Error.Message, StringComparison.Ordinal);
            Assert.True(past.Error.Shapes.Single().IsSame(side));
            Assert.True(past.Error.TryGetValue(DiagnosticValue.Bound, out double most));
            Assert.Equal(wide, most, 9);
            Assert.False(past.Error.TryGetValue(DiagnosticValue.Limit, out _));
        }
    }

    [Theory]
    [InlineData(Math.PI, "none")]
    [InlineData(Math.PI, "turned")]
    [InlineData(Math.PI / 2, "none")]
    [InlineData(Math.PI / 2, "moved")]
    [InlineData(2 * Math.PI - 1.745329e-4, "none")]
    [InlineData(2 * Math.PI - 1.745329e-4, "tilted")]
    public void Part_of_a_pointed_cones_side_thickened_inwards_is_its_part_of_the_whole(double angle, string place)
    {
        // A thickening is the solid the face, its offset and the strips joining their edges bound, not every point its normals
        // sweep (the owner's ruling, decision 2818): near the tip the normals cross the axis, and part of a turn holds nothing
        // past it. Half a cone at -2 was refused (offset.face-left-out, as the half lacked what crosses the axis)
        Face side = Of<ConicalSurface>(Place(Solid.Cone(10, 0, 20, Angle.FromRadians(angle)).Value.Shape, place));
        foreach (double t in new[] { 2, 0.1, 5, 11 })
        {
            double part = angle / (2 * Math.PI) * Turned((0, 20), (10, 0), (10 - t * C, -t * S), (0, 20 - t / S));
            Exactly(part, side.Thicken(-t, Mitred), $"-{t} mitred");
            Exactly(part, side.Thicken(-t, Round), $"-{t} round");
        }
        Assert.Equal(584.3109026736, Math.PI / (2 * Math.PI) * Turned((0, 20), (10, 0), (10 - 2 * C, -2 * S), (0, 20 - 2 / S)), 9);
        // The wide end's limit holds for part of a turn too
        Assert.Equal(OffsetDiagnostics.TooLarge, side.Thicken(-12, Mitred).Error!.Code);
    }

    [Fact]
    public void A_pointed_cones_side_that_cant_be_built_inwards_is_refused_as_at_its_apex()
    {
        // A needle cone's side thickened by a hundredth of its wide end's limit, with the default options (with Mitred's looser
        // tolerance it builds): its halves fail, said with offset.cone-apex, naming the face and giving no size (thinner or
        // thicker may build), not offset.too-large
        Face side = Of<ConicalSurface>(Solid.Cone(0.005, 0, 10).Value.Shape);
        var made = side.Thicken(-0.01 * 0.005 / Math.Cos(Math.Atan(0.0005)), Round);
        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.ConeApex, made.Error!.Code);
        Assert.Equal("The conical face comes to a point on its axis, and thickened towards its axis it couldn't be built, even split in two "
                     + "halves along the cone. A thick cone can be made as one cone less another.", made.Error.Message);
        Assert.True(made.Error.Shapes.Single().IsSame(side));
        Assert.False(made.Error.TryGetValue(DiagnosticValue.Bound, out _));
    }
}
