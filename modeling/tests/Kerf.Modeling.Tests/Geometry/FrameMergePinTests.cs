// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

/// <summary>
/// What R2 (one set of frames) must not change silently: written on the modeling layer's own Location, Plane and Axis
/// before they merge into the kernel's Placement, Frame3D and Axis3D, and kept passing after.
/// </summary>
public class FrameMergePinTests
{
    [Fact]
    public void Rounded_equality_is_kept_by_its_own_name()
    {
        // Near within 1e-9, not by 1e-3 (a distance of 1e-5 and an angle of 1e-5 radians since decision 53001)
        Assert.True(Placement.Translation(1, 2, 3).IsNear(Placement.Translation(1, 2, 3 + 1e-9)));
        Assert.False(Placement.Translation(1, 2, 3).IsNear(Placement.Translation(1, 2, 3.001)));
        Assert.True(Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)).IsNear(Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30 + 1e-9))));
        Assert.True(Frame3D.XY.IsNear(Frame3D.At(new Point3D(0, 0, 1e-9))));
        Assert.True(Axis3D.ZAxis.IsNear(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1e-9, 0, 1))));
        // The kernel's own equality is exact
        Assert.False(Placement.Translation(1, 2, 3) == Placement.Translation(1, 2, 3 + 1e-9));
        Assert.False(Frame3D.XY == Frame3D.At(new Point3D(0, 0, 1e-9)));
    }

    [Fact]
    public void Shapes_moved_by_one_placement_are_the_same()
    {
        var box = new Box(10, 20, 30);
        Placement shared = Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30));
        var a = shared * box;
        var b = shared * box;
        var c = (Placement.Translation(1, 2, 3) * Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30))) * box;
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
        Placement unnamed = Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30));
        Placement named = Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30), EulerSequence.IntrinsicXYZ);
        Assert.Equal(named.Transform, unnamed.Transform);
        Assert.NotEqual(Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30), EulerSequence.IntrinsicZXZ).Transform, unnamed.Transform);
    }

    [Fact]
    public void A_part_object_is_aligned_then_turned()
    {
        var align = new Alignment(Align.Minimum, Align.Center, Align.Maximum);
        var turned = new Box(4, 5, 6, Placement.Rotation(Angle.FromDegrees(30), Angle.FromDegrees(45), Angle.FromDegrees(60)), align);
        var then = Placement.Rotation(Angle.FromDegrees(30), Angle.FromDegrees(45), Angle.FromDegrees(60)) * new Box(4, 5, 6, align: align);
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
        Placement turn = Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30));
        var top = (turn * new Box(10, 20, 30)).Faces().GroupBy(Axis3D.ZAxis).Last()[0];
        Frame3D frame = Frame3D.Of(top);
        Frame3D expected = (turn * Placement.At(new Point3D(0, 0, 15))).Frame;
        Assert.True(frame.ZDirection.IsNear(expected.ZDirection));
        Assert.True(frame.Origin.IsNear(expected.Origin));
    }
}
