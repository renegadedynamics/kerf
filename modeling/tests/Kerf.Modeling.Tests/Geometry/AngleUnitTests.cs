// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// The modelling layer's angles are in degrees and the kernel's in radians, under different names (owner's ruling of
// 7 December 2026, unit R1): each pair is checked here, so that a rename can't make a call change its unit silently.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class AngleUnitTests
{
    private static readonly Vector3D X = new(1, 0, 0);
    private static readonly Vector3D Y = new(0, 1, 0);
    private static readonly Vector3D Up = new(0, 0, 1);

    [Fact]
    public void The_modelling_layers_signed_angle_of_vectors_is_in_degrees_and_the_kernels_in_radians()
    {
        Assert.Equal(90, X.SignedAngleInDegreesTo(Y, Up), 9);
        Assert.Equal(-90, X.SignedAngleInDegreesTo(Y), 9);
        Assert.Equal(Math.PI / 2, X.SignedAngleTo(Y, Up).Radians, 12);
    }

    [Fact]
    public void The_modelling_layers_signed_angle_of_directions_is_in_degrees_and_the_kernels_in_radians()
    {
        Direction3D x = Direction3D.UnitX, y = Direction3D.UnitY, up = Direction3D.UnitZ;
        Assert.Equal(90, x.SignedAngleInDegreesTo(y, up), 9);
        Assert.Equal(Math.PI / 2, x.SignedAngleTo(y, up).Radians, 12);
    }

    [Fact]
    public void The_modelling_layers_angle_is_in_degrees_and_the_kernels_in_radians()
    {
        Assert.Equal(90, X.AngleInDegreesTo(Y), 9);
        Assert.Equal(90, Direction3D.UnitX.AngleInDegreesTo(Y), 9);
        Assert.Equal(Math.PI / 2, X.AngleTo(Y).Radians, 12);
        Assert.Equal(Math.PI / 2, Direction3D.UnitX.AngleTo(Direction3D.UnitY).Radians, 12);
    }

    [Fact]
    public void An_axis_angle_is_in_degrees()
        => Assert.Equal(90, Axis.X.AngleInDegreesTo(Axis.Y), 9);
}
