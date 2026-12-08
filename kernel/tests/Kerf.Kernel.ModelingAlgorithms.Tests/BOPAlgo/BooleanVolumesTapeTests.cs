// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 7702 (perf finding 4): the check's volumes about two corners of a result's box integrate each face about the second
/// corner with the surface's points and normals evaluated for the first, given back where it asks for the same parameters in
/// the same order. The figures must be the bits of integrating each on its own, and the evaluations must really be given back.
/// </summary>
public class BooleanVolumesTapeTests(ITestOutputHelper output)
{
    private static Shape Spline(Shape shape) => TestShapes.Frozen(new Kerf.Engine.Construction.Api.NurbsConvert(shape).Shape());

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    public static TheoryData<string> Names() => [.. Cases.Keys];

    private static readonly Dictionary<string, Func<Shape>> Cases = new(StringComparer.Ordinal)
    {
        ["spline torus"] = () => Spline(Primitives.Torus(6, 1.5).Value.Shape),
        ["spline sphere, reversed"] = () => Spline(Primitives.Sphere(5).Value.Shape).Reversed(),
        ["spline cylinder, turned and moved"] = () => Spline(Primitives.Cylinder(3, 8).Value.Shape)
            .Moved(new Placement(new Transform3D().WithRotation(new Axis3D(new Point3D(1, 2, 3), new Direction3D(1, 1, 1)), 0.7)
                                 * new Transform3D().WithTranslation(new Vector3D(40, -3, 12)))),
        // Trimmed B-spline faces bounded by walked intersections, as a Boolean's result has
        ["spline torus less a spline box"] = () => Spline(Primitives.Torus(6, 1.5).Value.Shape)
            .Cut(Moved(Spline(Primitives.Box(8, 8, 8).Value.Shape), 1, 1, -4)).Value.Shape,
        ["box less a spline sphere"] = () => Primitives.Box(10, 10, 10).Value.Shape
            .Cut(Moved(Spline(Primitives.Sphere(4).Value.Shape), 10, 10, 10)).Value.Shape,
        ["cone and cylinder fused"] = () => Primitives.Cone(4, 1, 6).Value.Shape
            .Fuse(Moved(Primitives.Cylinder(2, 6).Value.Shape, 2, 0, 3)).Value.Shape,
    };

    private static (double, double, double) About(Shape shape, bool taped)
    {
        BoundingBox box = shape.Bounds().Value;
        if (taped)
        {
            return BooleanVolumes.VolumesAbout(shape, box.Minimum, box.Maximum);
        }
        // Each face about each corner on its own, summed as VolumesAbout sums them
        double low = 0, high = 0, parts = 0;
        foreach (Face face in shape.AllFaces())
        {
            double fromLow = MassPropertiesBuilder.VolumeAbout(face, box.Minimum, 1e-6), fromHigh = MassPropertiesBuilder.VolumeAbout(face, box.Maximum, 1e-6);
            low += fromLow;
            high += fromHigh;
            parts += Math.Abs(fromLow) + Math.Abs(fromHigh);
        }
        return (low, high, parts);
    }

    [Theory]
    [MemberData(nameof(Names))]
    public void The_volumes_about_two_corners_are_the_bits_integrated_each_on_its_own(string name)
    {
        Shape shape = Cases[name]();
        (double low, double high, double parts) = About(shape, taped: false);
        long given = NormalTape.s_given;
        (double lowTaped, double highTaped, double partsTaped) = About(shape, taped: true);
        given = NormalTape.s_given - given;
        output.WriteLine($"{name}: about low {low:R}, high {high:R}, parts {parts:R}; {given} evaluations given back");
        Assert.Equal(BitConverter.DoubleToInt64Bits(low), BitConverter.DoubleToInt64Bits(lowTaped));
        Assert.Equal(BitConverter.DoubleToInt64Bits(high), BitConverter.DoubleToInt64Bits(highTaped));
        Assert.Equal(BitConverter.DoubleToInt64Bits(parts), BitConverter.DoubleToInt64Bits(partsTaped));
        Assert.True(given > 0, "nothing was given back");
    }

    // A tape holds one face: a second face, or the first at another placement or orientation, is given nothing it recorded
    [Fact]
    public void A_tape_gives_back_only_to_the_face_it_recorded()
    {
        Shape torus = Spline(Primitives.Torus(6, 1.5).Value.Shape);
        Face face = torus.AllFaces()[0];
        NormalTape tape = NormalTape.Rent();
        double low = MassPropertiesBuilder.VolumeAbout(face, new Point3D(-8, -8, -2), 1e-6, tape);
        foreach (Shape other in new Shape[] { face.Reversed(), Moved(face, 0, 0, 1) })
        {
            tape.Replay();
            long given = NormalTape.s_given;
            double fresh = MassPropertiesBuilder.VolumeAbout(other, new Point3D(-8, -8, -2), 1e-6);
            Assert.Equal(BitConverter.DoubleToInt64Bits(fresh), BitConverter.DoubleToInt64Bits(MassPropertiesBuilder.VolumeAbout(other, new Point3D(-8, -8, -2), 1e-6, tape)));
            Assert.Equal(given, NormalTape.s_given);
        }
        // The face itself, about the same point, is given every evaluation, and the same figure
        tape.Replay();
        long before = NormalTape.s_given;
        Assert.Equal(BitConverter.DoubleToInt64Bits(low), BitConverter.DoubleToInt64Bits(MassPropertiesBuilder.VolumeAbout(face, new Point3D(-8, -8, -2), 1e-6, tape)));
        Assert.True(NormalTape.s_given > before);
        NormalTape.Return(tape);
    }

    // Every rented tape together holds at most NormalTape.Most points; past that a point isn't recorded, so isn't given back,
    // and a tape given back keeps at most NormalTape.Kept points' room
    [Fact]
    public void The_tapes_hold_no_more_than_their_room_together()
    {
        Face face = Spline(Primitives.Torus(6, 1.5).Value.Shape).AllFaces()[0];
        NormalTape tape = NormalTape.Rent();
        try
        {
            tape.Begin(face);
            tape.Pass(1e-6);
            for (int i = 0; i < NormalTape.Most + 4096; i++)
            {
                tape.Write(i, 0.5, new Point3D(i, 0, 0), new Vector3D(0, 0, 1));
            }
            Assert.True(NormalTape.ChunksHeld <= NormalTape.Most / 1024, $"{NormalTape.ChunksHeld} chunks held");
            tape.Replay();
            tape.Begin(face);
            tape.Pass(1e-6);
            Assert.True(tape.TryRead(0, 0.5, out Point3D first, out _));
            Assert.Equal(0, first.X);
            // -0 isn't 0 to the bit
            tape.Replay();
            tape.Begin(face);
            tape.Pass(1e-6);
            Assert.False(tape.TryRead(-0.0, 0.5, out _, out _));
        }
        finally
        {
            NormalTape.Return(tape);
        }
    }
}
