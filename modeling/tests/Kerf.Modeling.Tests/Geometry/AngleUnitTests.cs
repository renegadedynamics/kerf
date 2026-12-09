// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Every angle in both layers is an Angle (unit ANG, replacing R1's interim names in degrees): the measured angles of
// the kernel's vectors and directions and of the modelling layer's axes are Angles, read in either unit, and the signed
// angle takes its reference: the hidden -Z of build123d's default is gone.
using System.Reflection;
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class AngleUnitTests
{
    private static readonly Vector3D X = new(1, 0, 0);
    private static readonly Vector3D Y = new(0, 1, 0);
    private static readonly Vector3D Up = new(0, 0, 1);

    [Fact]
    public void A_signed_angle_of_vectors_is_an_angle_about_the_reference_given()
    {
        Assert.Equal(90, X.SignedAngleTo(Y, Up).Degrees, 9);
        Assert.Equal(-90, X.SignedAngleTo(Y, -Up).Degrees, 9);
        Assert.Equal(Math.PI / 2, X.SignedAngleTo(Y, Up).Radians, 12);
    }

    [Fact]
    public void A_signed_angle_of_directions_is_an_angle()
    {
        Direction3D x = Direction3D.UnitX, y = Direction3D.UnitY, up = Direction3D.UnitZ;
        Assert.Equal(90, x.SignedAngleTo(y, up).Degrees, 9);
        Assert.Equal(Math.PI / 2, x.SignedAngleTo(y, up).Radians, 12);
    }

    [Fact]
    public void The_signed_angle_has_no_default_reference()
    {
        foreach (Type type in new[] { typeof(Vector3D), typeof(Direction3D) })
        {
            foreach (MethodInfo method in type.GetMethods().Where(m => m.Name == "SignedAngleTo"))
            {
                Assert.DoesNotContain(method.GetParameters(), p => p.IsOptional);
            }
        }

        Assert.DoesNotContain(typeof(FrameExtensions).Assembly.GetTypes().SelectMany(t => t.GetMethods()), m => m.Name.Contains("InDegrees", StringComparison.Ordinal));
    }

    [Fact]
    public void An_unsigned_angle_is_an_angle()
    {
        Assert.Equal(90, X.AngleTo(Y).Degrees, 9);
        Assert.Equal(90, Direction3D.UnitX.ToVector().AngleTo(Y).Degrees, 9);
        Assert.Equal(Math.PI / 2, X.AngleTo(Y).Radians, 12);
        Assert.Equal(Math.PI / 2, Direction3D.UnitX.AngleTo(Direction3D.UnitY).Radians, 12);
    }

    [Fact]
    public void An_axis_angle_is_an_angle()
        => Assert.Equal(90, Axis3D.XAxis.AngleTo(Axis3D.YAxis).Degrees, 9);
}
