// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

/// <summary>
/// What R2 (one set of frames) must not change silently: written on the modelling layer's own Location, Plane and Axis
/// before they merge into the kernel's Placement, Frame3D and Axis3D, and kept passing after.
/// </summary>
public class FrameMergePinTests
{
    [Fact]
    public void Rounded_equality_is_kept_by_its_own_name()
    {
        // Five decimal places: equal within 1e-9, unequal by 1e-3
        Assert.True(new Translation(1, 2, 3) == new Translation(1, 2, 3 + 1e-9));
        Assert.False(new Translation(1, 2, 3) == new Translation(1, 2, 3.001));
        Assert.True(new Rotation(10, 20, 30) == new Rotation(10, 20, 30 + 1e-9));
        Assert.True(Plane.XY == new Plane(new Point3D(0, 0, 1e-9)));
        Assert.True(Axis.Z == new Axis(new Point3D(0, 0, 0), new Vector3D(1e-9, 0, 1)));
    }

    [Fact]
    public void Shapes_moved_by_one_placement_are_the_same()
    {
        var box = new Box(10, 20, 30);
        var shared = new Translation(1, 2, 3) * new Rotation(10, 20, 30);
        var a = shared * box;
        var b = shared * box;
        var c = (new Translation(1, 2, 3) * new Rotation(10, 20, 30)) * box;
        Assert.True(a.IsSame(b));
        Assert.True(a.Faces()[2].IsSame(b.Faces()[2]));
        Assert.True(box.Located(shared).IsSame(a));
        // Built separately from the same numbers: another datum, so not the same shape
        Assert.False(a.IsSame(c));
        Assert.False(a.IsSame(box));
    }

    [Fact]
    public void An_unnamed_sequence_is_intrinsic_XYZ()
    {
        var unnamed = new Rotation(10, 20, 30);
        var named = new Rotation(10, 20, 30, Intrinsic.XYZ);
        Assert.Equal(named.ToTransform3D(), unnamed.ToTransform3D());
        Assert.NotEqual(new Rotation(10, 20, 30, Intrinsic.ZXZ).ToTransform3D(), unnamed.ToTransform3D());
    }

    [Fact]
    public void A_part_object_is_aligned_then_turned()
    {
        var align = new Alignment(Align.Minimum, Align.Center, Align.Maximum);
        var turned = new Box(4, 5, 6, new Rotation(30, 45, 60), align);
        var then = new Rotation(30, 45, 60) * new Box(4, 5, 6, align: align);
        Assert.Equal(then.Volume, turned.Volume, 9);
        var expected = then.Vertices().Select(v => v.Point).OrderBy(p => p.X).ThenBy(p => p.Y).ToArray();
        var actual = turned.Vertices().Select(v => v.Point).OrderBy(p => p.X).ThenBy(p => p.Y).ToArray();
        Assert.Equal(expected.Length, actual.Length);
        for (int i = 0; i < expected.Length; i++)
        {
            Assert.True(expected[i].IsNear(actual[i]), $"{expected[i]} != {actual[i]}");
        }
    }

    [Fact]
    public void A_frame_from_a_turned_face_is_near_the_turned_frame()
    {
        var turn = new Rotation(10, 20, 30);
        var top = (turn * new Box(10, 20, 30)).Faces().GroupBy(Axis.Z).Last()[0];
        var frame = new Plane(top);
        var expected = new Plane(turn * new Location(new Point3D(0, 0, 15)));
        Assert.True(frame.ZDirection.IsNear(expected.ZDirection));
        Assert.True(frame.Origin.IsNear(expected.Origin));
    }
}
