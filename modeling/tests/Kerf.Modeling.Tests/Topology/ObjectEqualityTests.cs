// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// An object's <c>==</c> is the kernel's: the same shape at the same placement in the same orientation
/// (<c>IsSameAndOriented</c>; decision 67005). <c>IsSame</c> leaves the orientation out; the hash suits both.
/// </summary>
public class ObjectEqualityTests
{
    [Fact]
    public void A_reversed_copy_is_the_same_shape_but_not_equal()
    {
        var box = new Box(1, 2, 3);
        ModelShape reversed = ModelShape.For(box.Shape.Reversed());
        Assert.False(box == reversed);
        Assert.True(box != reversed);
        Assert.False(box.Equals(reversed));
        Assert.False(box.Equals((object)reversed));
        Assert.True(box.IsSame(reversed));
        Assert.Equal(box.GetHashCode(), reversed.GetHashCode());
        // Reversed twice it is the original's orientation again
        Assert.True(box == ModelShape.For(reversed.Shape.Reversed()));
    }

    [Fact]
    public void The_same_shape_in_the_same_orientation_is_equal_whatever_its_label_colour_or_class()
    {
        var box = new Box(1, 2, 3);
        Assert.True(box == ModelShape.For(box.Shape));
        Assert.True(box == box.WithLabel("lid").WithColor(new Color(1, 0, 0)));
        Assert.Equal(box.GetHashCode(), box.WithLabel("lid").GetHashCode());
    }

    [Fact]
    public void A_copy_moved_or_equal_by_value_is_not_the_same()
    {
        var box = new Box(1, 2, 3);
        Assert.False(box == box.Moved(Placement.Translation(1, 0, 0)));
        // Two placements equal by value are two data: shapes placed by them aren't the same shape
        var a = box.Moved(Placement.Translation(1, 0, 0));
        var b = box.Moved(Placement.Translation(1, 0, 0));
        Assert.Equal(a.Placement, b.Placement);
        Assert.False(a == b);
        Assert.False(a.IsSame(b));
    }

    [Fact]
    public void Empty_objects_are_equal_only_in_one_class()
    {
        Assert.True(new Part() == new Part());
        Assert.True(new Sketch().Equals(new Sketch()));
        Assert.False(new Part().Equals(new Sketch()));
        Assert.False(new Part() == new Box(1, 1, 1));
        ModelShape? none = null;
        Assert.True(none == null);
        Assert.False(new Part() == none);
    }
}
