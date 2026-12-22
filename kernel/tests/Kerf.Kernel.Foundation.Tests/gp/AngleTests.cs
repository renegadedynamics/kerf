// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Runtime.CompilerServices;
using Kerf.Geometry;

namespace Kerf.Kernel.Foundation.Tests;

/// <summary>The angle type (unit ANG): held as given with its unit, compared by radians, never a bare number.</summary>
public class AngleTests
{
    [Fact]
    public void Every_whole_degree_reads_back_exactly_where_radians_alone_would_not()
    {
        int lossy = 0;
        for (int d = 0; d <= 360; d++)
        {
            Assert.Equal((double)d, Angle.FromDegrees(d).Degrees);
            Assert.Equal(-(double)d, Angle.FromDegrees(-d).Degrees);
            if (d * (Math.PI / 180) * (180 / Math.PI) != d)
            {
                lossy++;
            }
        }

        // The reason the unit is kept: 38 of the 361 whole degrees don't survive a trip through radians (30 among them)
        Assert.Equal(38, lossy);
        Assert.NotEqual(30.0, Angle.FromRadians(Angle.FromDegrees(30).Radians).Degrees);
    }

    [Fact]
    public void Radians_read_back_exactly_and_the_other_unit_is_one_multiplication()
    {
        foreach (double r in new[] { 0.0, 1e-12, 0.1, Math.PI / 3, Math.PI, -2.5, 6.283185307179586, 1e6 })
        {
            Assert.Equal(r, Angle.FromRadians(r).Radians);
            Assert.Equal(r * (180.0 / Math.PI), Angle.FromRadians(r).Degrees);
        }

        foreach (double d in new[] { 0.0, 0.5, 30, 45, 60, 89.999, 270, -720, 3600 })
        {
            // The same constant and form Kerf.Modeling converted with (Constants.DegToRad), so its sends keep their bits
            Assert.Equal(BitConverter.DoubleToInt64Bits(d * (Math.PI / 180.0)), BitConverter.DoubleToInt64Bits(Angle.FromDegrees(d).Radians));
        }
    }

    [Fact]
    public void Is_sixteen_bytes_and_its_default_is_the_unitless_zero()
    {
        Assert.Equal(16, Unsafe.SizeOf<Angle>());
        Assert.Equal(0.0, default(Angle).Radians);
        Assert.Equal(0.0, default(Angle).Degrees);
        Assert.Equal(Angle.Zero, default);
        Assert.Equal("0", default(Angle).ToString());
        Assert.Equal("0", Angle.Zero.ToString());
        Assert.Equal("0.00", Angle.Zero.ToString("F2", null));
        Assert.Equal("0°", Angle.FromDegrees(0).ToString());
        Assert.Equal("0 rad", Angle.FromRadians(0).ToString());
        Assert.Equal("0°", Angle.FromDegrees(-0.0).ToString());
        Assert.Equal("0 rad", Angle.FromRadians(-0.0).ToString());
    }

    private readonly record struct Held(int Count, Angle Turn);

    [Fact]
    public void The_unitless_zero_takes_the_unit_of_what_it_is_operated_on_with()
    {
        // The owner's ruling (review 1, F8): Zero ± x is x in x's unit, x ± Zero is x, Zero ± Zero is Zero
        Assert.Equal(30.0, (Angle.Zero + Angle.FromDegrees(30)).Degrees);
        Assert.Equal("30°", (Angle.Zero + Angle.FromDegrees(30)).ToString());
        Assert.Equal("0.5 rad", (Angle.Zero + Angle.FromRadians(0.5)).ToString());
        Assert.Equal("30°", (Angle.FromDegrees(30) + Angle.Zero).ToString());
        Assert.Equal("-30°", (Angle.Zero - Angle.FromDegrees(30)).ToString());
        Assert.Equal("30°", (Angle.FromDegrees(30) - Angle.Zero).ToString());
        Assert.Equal("0", (Angle.Zero + Angle.Zero).ToString());
        Assert.Equal("0", (Angle.Zero - Angle.Zero).ToString());
        // A zero made in a unit keeps it: mixed with the other unit, in radians, as any two units
        Assert.Equal("0°", (Angle.FromDegrees(0) + Angle.Zero).ToString());
        Assert.Equal("30°", (Angle.FromDegrees(0) + Angle.FromDegrees(30)).ToString());
        Assert.EndsWith(" rad", (Angle.FromDegrees(0) + Angle.FromRadians(0.5)).ToString());

        // Sums folded from default, and a struct's field left at default
        Assert.Equal(90.0, new[] { 30.0, 60.0 }.Select(Angle.FromDegrees).Aggregate(default(Angle), (sum, a) => sum + a).Degrees);
        Assert.Equal("90°", new[] { 30.0, 60.0 }.Select(Angle.FromDegrees).Aggregate(Angle.Zero, (sum, a) => sum + a).ToString());
        Held held = default;
        Assert.Equal("45°", (held.Turn + Angle.FromDegrees(45)).ToString());
        Assert.Equal("0", held.Turn.ToString());

        // Negation, scaling, wrapping and absolute value keep it unitless, and never print a sign
        Assert.Equal("0", (-Angle.Zero).ToString());
        Assert.Equal("0", (Angle.Zero * -3).ToString());
        Assert.Equal("0", (-2.5 * Angle.Zero).ToString());
        Assert.Equal("0", (Angle.Zero / -4).ToString());
        Assert.Equal("0", Angle.Zero.Wrapped().ToString());
        Assert.Equal("0", Angle.Zero.WrappedSigned().ToString());
        Assert.Equal("0", Angle.Zero.Absolute().ToString());
        Assert.Throws<OverflowException>(() => Angle.Zero * double.PositiveInfinity);
        Assert.Equal(0.0, Angle.Zero / Angle.FromDegrees(30));

        // Equal to every zero, hashing alike, and ordered among angles
        Assert.True(Angle.Zero == Angle.FromDegrees(0) && Angle.Zero == Angle.FromRadians(-0.0));
        Assert.Equal(Angle.FromDegrees(0).GetHashCode(), Angle.Zero.GetHashCode());
        Assert.Equal(0, Angle.Zero.CompareTo(Angle.FromRadians(0)));
        Assert.True(Angle.Zero.CompareTo(Angle.FromDegrees(1)) < 0);
        Assert.True(Angle.Zero.CompareTo(Angle.FromDegrees(-1)) > 0);
    }

    [Fact]
    public void The_hand_conversion_with_pi_first_is_not_always_the_same_angle()
    {
        // As the remarks say: d * Math.PI / 180 differs from FromDegrees(d) for 93 of the 361 whole degrees
        int differ = Enumerable.Range(0, 361).Count(d => Angle.FromDegrees(d) != Angle.FromRadians(d * Math.PI / 180));
        Assert.Equal(93, differ);
        Assert.All(Enumerable.Range(0, 361), d => Assert.Equal(Angle.FromDegrees(d), Angle.FromRadians(d * (Math.PI / 180))));
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(double.NegativeInfinity)]
    public void Refuses_a_number_that_is_not_finite(double value)
    {
        Assert.Equal("degrees", Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Angle.FromDegrees(value)).ParamName);
        Assert.Equal("radians", Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Angle.FromRadians(value)).ParamName);
    }

    [Fact]
    public void Equality_order_and_hash_go_by_radians()
    {
        Assert.True(Angle.FromDegrees(180) == Angle.FromRadians(Math.PI));
        Assert.Equal(Angle.FromDegrees(180).GetHashCode(), Angle.FromRadians(Math.PI).GetHashCode());
        Assert.True(Angle.FromDegrees(0) == Angle.FromRadians(-0.0));
        Assert.Equal(Angle.FromDegrees(-0.0).GetHashCode(), Angle.Zero.GetHashCode());
        Assert.True(Angle.FromDegrees(30) != Angle.FromDegrees(-30));
        Assert.True(Angle.FromDegrees(1) < Angle.FromRadians(0.02));
        Assert.True(Angle.FromRadians(0.02) > Angle.FromDegrees(1));
        Assert.True(Angle.FromDegrees(90) <= Angle.RightAngle && Angle.FromDegrees(90) >= Angle.RightAngle);
        Assert.Equal(0, Angle.FromDegrees(180).CompareTo(Angle.FromRadians(Math.PI)));
        Assert.Equal(1, ((IComparable)Angle.Zero).CompareTo(null));
        Assert.ThrowsAny<ArgumentException>(() => ((IComparable)Angle.Zero).CompareTo(0.0));
        Assert.False(Angle.Zero.Equals(0.0));   // never equal to a bare number
        Assert.Equal(
            [Angle.FromDegrees(-10), Angle.Zero, Angle.FromRadians(0.1), Angle.FromDegrees(30)],
            new[] { Angle.FromDegrees(30), Angle.FromRadians(0.1), Angle.FromDegrees(-10), Angle.Zero }.Order());
    }

    [Fact]
    public void Arithmetic_keeps_a_shared_unit_and_mixes_in_radians()
    {
        Assert.Equal("90°", (Angle.FromDegrees(30) + Angle.FromDegrees(60)).ToString());
        Assert.Equal(90.0, (Angle.FromDegrees(30) + Angle.FromDegrees(60)).Degrees);
        Assert.Equal("-30°", (Angle.FromDegrees(30) - Angle.FromDegrees(60)).ToString());
        Assert.Equal("0.75 rad", (Angle.FromRadians(0.5) + Angle.FromRadians(0.25)).ToString());
        Angle mixed = Angle.FromDegrees(90) + Angle.FromRadians(1);
        Assert.Equal(90 * (Math.PI / 180.0) + 1, mixed.Radians);
        Assert.EndsWith(" rad", mixed.ToString());
        Assert.Equal("-45°", (-Angle.FromDegrees(45)).ToString());
        Assert.Equal("120°", (Angle.FromDegrees(30) * 4).ToString());
        Assert.Equal("120°", (4 * Angle.FromDegrees(30)).ToString());
        Assert.Equal("15°", (Angle.FromDegrees(30) / 2).ToString());
        Assert.Equal(3.0, Angle.FromDegrees(90) / Angle.FromDegrees(30));
        Assert.Equal(0.5, Angle.FromDegrees(90) / Angle.HalfTurn);
        Assert.Equal(Math.PI / 2 / 1, Angle.FromDegrees(90) / Angle.FromRadians(1), 15);
    }

    [Fact]
    public void A_result_that_is_not_finite_is_refused()
    {
        Assert.Throws<OverflowException>(() => Angle.FullTurn * 1e308);
        Assert.Throws<OverflowException>(() => Angle.FullTurn / 0);
        Assert.Throws<OverflowException>(() => Angle.FromDegrees(double.MaxValue) + Angle.FromDegrees(double.MaxValue));
        Assert.Throws<DivideByZeroException>(() => Angle.FullTurn / Angle.Zero);
    }

    [Fact]
    public void No_angle_is_normalized_unless_asked()
    {
        Assert.Equal(720.0, Angle.FromDegrees(720).Degrees);
        Assert.Equal(-30.0, Angle.FromDegrees(-30).Degrees);
        Assert.Equal("330°", Angle.FromDegrees(-30).Wrapped().ToString());
        Assert.Equal("0°", Angle.FromDegrees(720).Wrapped().ToString());
        Assert.Equal("0°", Angle.FromDegrees(-720).Wrapped().ToString());
        Assert.Equal("10°", Angle.FromDegrees(370).Wrapped().ToString());
        Assert.Equal("-170°", Angle.FromDegrees(190).WrappedSigned().ToString());
        Assert.Equal("180°", Angle.FromDegrees(-180).WrappedSigned().ToString());
        Assert.Equal("180°", Angle.FromDegrees(180).WrappedSigned().ToString());
        Assert.Equal(Math.PI / 2, Angle.FromRadians(Math.PI / 2 + 4 * Math.PI).Wrapped().Radians, 12);
        Assert.True(Angle.FromRadians(-1e-20).Wrapped().Radians is >= 0 and < 2 * Math.PI);
        Assert.Equal("30°", Angle.FromDegrees(-30).Absolute().ToString());
    }

    [Fact]
    public void Prints_in_its_own_unit_in_the_invariant_culture()
    {
        Assert.Equal("30°", Angle.FromDegrees(30).ToString());
        Assert.Equal("0.5235987755982988 rad", Angle.FromRadians(Math.PI / 6).ToString());
        Assert.Equal("90°", Angle.RightAngle.ToString());
        Assert.Equal("180°", Angle.HalfTurn.ToString());
        Assert.Equal("360°", Angle.FullTurn.ToString());
        CultureInfo was = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("fr-FR");
            Assert.Equal("12.5°", Angle.FromDegrees(12.5).ToString());
            Assert.Equal("12.50°", Angle.FromDegrees(12.5).ToString("F2", null));
            Assert.Equal("12,50°", Angle.FromDegrees(12.5).ToString("F2", CultureInfo.CurrentCulture));
        }
        finally
        {
            CultureInfo.CurrentCulture = was;
        }
    }
}
