// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Placement;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>The placement a script writes (unit R2, decisions 45001-45003): Placement's factories, the frame presets and
/// the Euler sequence that a default names.</summary>
public class PlacementScriptTests
{
    private static Angle D(double degrees) => Angle.FromDegrees(degrees);

    private static void Near(Point3D expected, Point3D actual) => Assert.True(expected.DistanceTo(actual) < 1e-12, $"{expected} != {actual}");

    private static void Near(Direction3D expected, Direction3D actual) => Assert.True(expected.IsEqual(actual, Angle.FromRadians(1e-12)), $"{expected} != {actual}");

    [Fact]
    public void The_factories_read_as_a_script_with_using_static()
    {
        Placement moved = Translation(0, 0, 7) * Rotation(x: D(90));
        Near(new Point3D(0, 0, 7), moved.Origin);
        // X turned 90° about X takes Y to Z
        Near(Direction3D.UnitZ, moved.Frame.YDirection);
        Near(new Point3D(1, 2, 3), Translation(new Vector3D(1, 2, 3)).Origin);
        Near(new Point3D(4, 5, 6), At(new Point3D(4, 5, 6), z: D(45)).Origin);
    }

    [Fact]
    public void The_identity_is_the_default_and_has_no_datum()
    {
        Assert.True(Identity.IsIdentity);
        Assert.True(default(Placement).IsIdentity);
        Assert.Equal(Identity, default(Placement));
        // A zero rotation or translation moves nothing: a datum of its own, so not the identity placement, but equal to it
        Assert.False(Rotation().IsIdentity);
        Assert.False(Rotation(Axis3D.ZAxis, D(0)).IsIdentity);
    }

    [Fact]
    public void Equal_placements_hash_alike_however_they_were_built()
    {
        // Equality compares what the placements do to a point, exactly, whatever the transformation's form (decision 45011)
        Placement[] zero = [Identity, default, Translation(0, 0, 0), Rotation(Axis3D.ZAxis, D(0)), Rotation(), At(new Point3D(0, 0, 0)),
                            Translation(1, 0, 0) * Translation(-1, 0, 0)];
        foreach (Placement a in zero)
        {
            foreach (Placement b in zero)
            {
                Assert.True(a == b, $"{a} != {b}");
                Assert.Equal(a.GetHashCode(), b.GetHashCode());
            }
        }

        Assert.Single(new HashSet<Placement>(zero));
        Assert.Equal(2, new HashSet<Placement> { Identity, Translation(0, 0, 1e-300) }.Count);
        Assert.Single(new HashSet<Placement> { Translation(1, 2, 3), At(new Point3D(1, 2, 3)), Translation(1, 2, 3) });
        // Exact: a turn computed near the identity is not the identity
        Assert.NotEqual(Identity, Rotation(Axis3D.ZAxis, D(1e-12)));
    }

    [Fact]
    public void An_unnamed_Euler_sequence_is_intrinsic_XYZ()
    {
        Assert.Equal(EulerSequence.IntrinsicXYZ, default(EulerSequence));
        Assert.Equal(0, (int)EulerSequence.IntrinsicXYZ);
        Assert.Equal(Rotation(D(10), D(20), D(30), EulerSequence.IntrinsicXYZ).Transform, Rotation(D(10), D(20), D(30)).Transform);
        Assert.NotEqual(Rotation(D(10), D(20), D(30), EulerSequence.IntrinsicZXZ).Transform, Rotation(D(10), D(20), D(30)).Transform);
        Assert.Equal(24, Enum.GetValues<EulerSequence>().Length);
    }

    [Fact]
    public void A_number_that_is_no_sequence_is_refused()
        => Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Rotation(D(10), D(20), D(30), (EulerSequence)24));

    [Fact]
    public void Euler_angles_read_back_in_any_sequence()
    {
        foreach (EulerSequence sequence in Enum.GetValues<EulerSequence>())
        {
            Placement turned = Rotation(D(10), D(20), D(30), sequence);
            var (a, b, c) = turned.ToEulerAngles(sequence);
            Assert.Equal(turned.Transform, Rotation(a, b, c, sequence).Transform, new TransformNear());
        }

        Placement placed = Translation(1, 2, 3).WithEulerAngles(D(40), D(50), D(60));
        Near(new Point3D(1, 2, 3), placed.Origin);
        var (alpha, beta, gamma) = placed.ToEulerAngles();
        Assert.Equal(40, alpha.Degrees, 1e-9);
        Assert.Equal(50, beta.Degrees, 1e-9);
        Assert.Equal(60, gamma.Degrees, 1e-9);
        Near(new Point3D(7, 8, 9), placed.WithOrigin(new Point3D(7, 8, 9)).Origin);
        Assert.Equal(placed.Transform.ToRotation(), placed.WithOrigin(new Point3D(7, 8, 9)).Transform.ToRotation(), new TransformNear());
    }

    [Fact]
    public void A_frame_and_its_placement_are_one_another()
    {
        var frame = new Frame3D(new Point3D(1, 2, 3), new Direction3D(0, 0, 1), new Direction3D(1, 1, 0));
        Frame3D back = FromFrame(frame).Frame;
        Near(frame.Origin, back.Origin);
        Near(frame.XDirection, back.XDirection);
        Near(frame.YDirection, back.YDirection);
        Near(frame.ZDirection, back.ZDirection);
        Assert.Equal(FromTransform(FromFrame(frame).Transform).Transform, FromFrame(frame).Transform);
    }

    [Fact]
    public void A_mirrored_placement_stays_right_handed()
    {
        Placement placed = Translation(1, 2, 3) * Rotation(D(10), D(20), D(30));
        Placement mirrored = placed.Mirrored(Frame3D.YZ);
        Near(new Point3D(-1, 2, 3), mirrored.Origin);
        Frame3D frame = mirrored.Frame;
        Near(frame.ZDirection, new Direction3D(frame.XDirection.Cross(frame.YDirection)));
        Assert.Equal(1.0, mirrored.Transform.ScaleFactor);
    }

    [Fact]
    public void Each_preset_is_a_right_handed_frame_at_the_origin_with_exact_zeros()
    {
        (Frame3D Frame, Direction3D X, Direction3D Z)[] presets =
        [
            (Frame3D.XY, Direction3D.UnitX, Direction3D.UnitZ),
            (Frame3D.YZ, Direction3D.UnitY, Direction3D.UnitX),
            (Frame3D.ZX, Direction3D.UnitZ, Direction3D.UnitY),
            (Frame3D.XZ, Direction3D.UnitX, -Direction3D.UnitY),
            (Frame3D.YX, Direction3D.UnitY, -Direction3D.UnitZ),
            (Frame3D.ZY, Direction3D.UnitZ, -Direction3D.UnitX),
            (Frame3D.Back, -Direction3D.UnitX, Direction3D.UnitY),
            (Frame3D.Left, -Direction3D.UnitY, -Direction3D.UnitX),
            (Frame3D.Bottom, Direction3D.UnitX, -Direction3D.UnitZ),
        ];
        foreach (var (frame, x, z) in presets)
        {
            Assert.Equal(Point3D.Origin, frame.Origin);
            Assert.Equal(x, frame.XDirection);
            Assert.Equal(z, frame.ZDirection);
            Assert.Equal(new Direction3D(frame.ZDirection.Cross(frame.XDirection)), frame.YDirection);
            foreach (double c in new[] { frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z, frame.YDirection.X, frame.YDirection.Y,
                                         frame.YDirection.Z, frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z })
            {
                Assert.False(c == 0 && double.IsNegative(c), $"{frame} has a -0");
            }
        }

        Frame3D iso = Frame3D.Isometric;
        Near(new Direction3D(1, 1, 0), iso.XDirection);
        Near(new Direction3D(1, -1, 1), iso.ZDirection);
        Near(new Direction3D(-1, 1, 2), iso.YDirection);
    }

    [Fact]
    public void Shapes_moved_by_one_placement_are_the_same_shape()
    {
        Shape box = Solid.Box(1, 2, 3, Frame3D.XY).Value.Shape;
        Placement shared = Translation(1, 2, 3) * Rotation(D(10), D(20), D(30));
        Assert.True(box.Moved(shared).IsSame(box.Moved(shared)));
        Placement copy = shared;
        Assert.True(box.Moved(shared).IsSame(box.Moved(copy)));
        // The same numbers built again are another datum: equal placements, not the same shape
        Placement again = Translation(1, 2, 3) * Rotation(D(10), D(20), D(30));
        Assert.Equal(shared, again);
        Assert.False(box.Moved(shared).IsSame(box.Moved(again)));
    }

    [Fact]
    public void The_geometric_values_an_intersection_gives_are_IGeometry()
    {
        Assert.IsAssignableFrom<IGeometry>(Axis3D.ZAxis);
        Assert.IsAssignableFrom<IGeometry>(Frame3D.XY);
        Assert.IsAssignableFrom<IGeometry>(Identity);
    }

    private sealed class TransformNear : IEqualityComparer<Transform3D>
    {
        public bool Equals(Transform3D a, Transform3D b)
        {
            foreach (var p in new[] { new Point3D(1, 0, 0), new Point3D(0, 1, 0), new Point3D(0, 0, 1) })
            {
                if ((a * p).DistanceTo(b * p) > 1e-12)
                {
                    return false;
                }
            }

            return true;
        }

        public int GetHashCode(Transform3D t) => 0;
    }
}
