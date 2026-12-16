// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Review 1 of lane SW2 (S1, decision 91053): a check of data only Kerf makes (its patches, fits and measured boxes) is a
// fault in Kerf if it fires, so Diagnostic.Whose says Bug of it, never Caller, while the exception stays the kernel's
// argument type with its words.

using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests.GeomConvert;

public class InternalFaultTests
{
    [Fact]
    public void A_patch_whose_coefficients_dont_fill_it_is_a_bug()
    {
        var thrown = KernelAssert.Throws<ArgumentException>(() => new BernsteinPatch(1, 0, 3, new double[1]));
        Assert.Contains("The coefficients don't fill the patch.", thrown.Message, StringComparison.Ordinal);
        Assert.Equal(Whose.Bug, Diagnostic.Whose(thrown));
    }

    [Fact]
    public void A_known_box_that_isnt_finite_is_a_bug()
    {
        var infinite = new BoundingBox(new Point3D(0, 0, 0), new Point3D(double.PositiveInfinity, 1, 1));
        var thrown = KernelAssert.Throws<ArgumentException>(() => ShapeBox.Known(infinite));
        Assert.Equal(Whose.Bug, Diagnostic.Whose(thrown));
    }
}
