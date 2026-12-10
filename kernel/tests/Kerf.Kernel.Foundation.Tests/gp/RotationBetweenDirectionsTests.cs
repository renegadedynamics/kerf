// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.Foundation.Tests;

/// <summary>
/// <see cref="Transform3D.Rotation(in Direction3D, in Direction3D)"/> (decision 67002): OCCT's quaternion written without
/// its cancellations turns <c>from</c> onto <c>to</c> to about an ulp at every distance from opposite, down to a subnormal
/// <c>|from + to|</c>, where OCCT's own form (<c>gp_Quaternion::SetRotation</c>) loses up to the angle itself. Only exactly
/// opposite directions take OCCT's rule.
/// </summary>
public class RotationBetweenDirectionsTests(ITestOutputHelper output)
{
    private const int Pairs = 400_000;

    // Review 1's pairs, where the first form (from the halfway direction) gave 0.894, 1.99999999999999, 5.1e-9 and 9.2e-10
    private static readonly (Direction3D From, Direction3D To)[] ReviewPairs =
    [
        (new(0.6, 0.8, 1e-20), new(-0.6, -0.8, -1.0000000000000002e-20)),
        (new(0.9999999999999996, -2.8937675903049942e-08, 3.6514318955643256e-26),
         new(-0.9999999999999996, 2.8937675903049942e-08, -3.651431895564317e-26)),
        (new(1, 1e-8, 0), new(-1, -1.0000000000000002e-8, 0)),
        (new(0.6, 0.8, 1e-9), new(-0.6, -0.8, -1.0000000000000002e-9)),
    ];

    [Fact]
    public void Review_1s_pairs_turn_from_onto_to_with_the_three_forms()
    {
        foreach ((Direction3D from, Direction3D to) in ReviewPairs)
        {
            Assert.True(Error(Transform3D.Rotation(from, to), from, to) <= 1e-15, $"{Show(from)} -> {Show(to)}");
            Assert.True(Error(Transform3D.Rotation(from, to, new Direction3D(0, 0, 1)), from, to) <= 1e-15);
            Assert.True(Error(Placement.Rotation(from, to).Transform, from, to) <= 1e-15);
        }
    }

    [Fact]
    public void A_seeded_sweep_turns_from_onto_to_to_an_ulp_at_every_distance_from_opposite_and_OCCTs_form_is_measured()
    {
        var random = new Random(67002);
        // By the decade of |from + to| (the binary64 sum, exact near opposite); 1 below the normal range for subnormal
        var worstMine = new SortedDictionary<int, (double Error, int Count, string Case)>();
        double worstOcct = 0.0, worstOrthonormal = 0.0, worstDeterminant = 0.0;
        string worstOcctCase = "";
        int exactlyOpposite = 0;
        for (int i = 0; i < Pairs; i++)
        {
            (Direction3D from, Direction3D to, string kind) = Pair(random, i);
            if (from.X == -to.X && from.Y == -to.Y && from.Z == -to.Z)
            {
                exactlyOpposite++;
                continue;
            }

            Transform3D mine = Transform3D.Rotation(from, to);
            Transform3D occt = Transform3D.Rotation(new Quaternion3(new Vector3D(from), new Vector3D(to)));
            double errorMine = Error(mine, from, to);
            double errorOcct = Error(occt, from, to);
            int bin = Decade(from, to);
            worstMine.TryGetValue(bin, out var w);
            worstMine[bin] = errorMine > w.Error || w.Count == 0
                ? (errorMine, w.Count + 1, $"{kind} {Show(from)} -> {Show(to)}")
                : (w.Error, w.Count + 1, w.Case);
            if (errorOcct > worstOcct)
            {
                worstOcct = errorOcct;
                worstOcctCase = $"{kind} {Show(from)} -> {Show(to)}";
            }

            (double orthonormal, double determinant) = Orthonormality(mine);
            worstOrthonormal = Math.Max(worstOrthonormal, orthonormal);
            worstDeterminant = Math.Max(worstDeterminant, determinant);
            Assert.Equal(TransformForm.Rotation, mine.Form);
            Assert.Equal(1.0, mine.ScaleFactor);
        }

        foreach ((int bin, var w) in worstMine)
        {
            output.WriteLine($"|from + to| {(bin == -400 ? "0" : bin == -309 ? "subnormal" : "1e" + bin),-10} {w.Count,7} pairs: worst {w.Error:R}");
        }

        var worst = worstMine.MaxBy(p => p.Value.Error);
        output.WriteLine($"{Pairs} pairs, {exactlyOpposite} exactly opposite left out; {worstMine.Count} bins");
        output.WriteLine($"worst |R·from - to|: {worst.Value.Error:R} ({worst.Value.Case})");
        output.WriteLine($"worst |R·from - to| of OCCT's form: {worstOcct:R} ({worstOcctCase})");
        output.WriteLine($"worst |RᵀR - I| {worstOrthonormal:R}, worst |det R - 1| {worstDeterminant:R}");
        Assert.True(worstMine.ContainsKey(-309) && worstMine.Keys.Count(k => k <= -12) >= 290, "the bins down to subnormal are reached");
        // Measured 8.3e-16; the bar is 1e-12, the margin is for other platforms' Math.Pow and Math.Cos picking other pairs
        Assert.True(worst.Value.Error <= 2e-15, $"{worst.Value.Error:R} at {worst.Value.Case}");
        // Measured through the transformed basis, so the measure itself rounds: a few ulps.
        Assert.True(worstOrthonormal <= 4e-15, $"orthonormality: {worstOrthonormal:R}");
        Assert.True(worstDeterminant <= 4e-15, $"determinant: {worstDeterminant:R}");
    }

    private static int Decade(Direction3D from, Direction3D to)
    {
        double sx = from.X + to.X, sy = from.Y + to.Y, sz = from.Z + to.Z;
        double largest = Math.Max(Math.Abs(sx), Math.Max(Math.Abs(sy), Math.Abs(sz)));
        if (largest == 0.0)
        {
            return -400;
        }

        double norm = largest * Math.Sqrt((sx / largest) * (sx / largest) + (sy / largest) * (sy / largest) + (sz / largest) * (sz / largest));
        return norm < double.Epsilon * Math.Pow(2, 52) ? -309 : (int)Math.Floor(Math.Log10(norm));
    }

    [Fact]
    public void Parallel_directions_give_the_identity()
    {
        var random = new Random(1);
        for (int i = 0; i < 1000; i++)
        {
            Direction3D d = RandomDirection(random);
            Transform3D r = Transform3D.Rotation(d, d);
            Assert.True(Error(r, new Direction3D(1, 0, 0), new Direction3D(1, 0, 0)) <= 1e-15);
            Assert.True(Error(r, new Direction3D(0, 1, 0), new Direction3D(0, 1, 0)) <= 1e-15);
            Assert.True(Error(r, new Direction3D(0, 0, 1), new Direction3D(0, 0, 1)) <= 1e-15);
        }
    }

    [Fact]
    public void Exactly_opposite_directions_turn_about_from_cross_X_or_from_cross_Z_as_OCCT()
    {
        // from.Z² > from.X²: about from × X.
        Transform3D aboutY = Transform3D.Rotation(new Direction3D(0, 0, 1), new Direction3D(0, 0, -1));
        AssertMaps(aboutY, new Vector3D(0, 1, 0), new Vector3D(0, 1, 0));
        AssertMaps(aboutY, new Vector3D(1, 0, 0), new Vector3D(-1, 0, 0));

        // Otherwise about from × Z.
        Transform3D aboutMinusY = Transform3D.Rotation(new Direction3D(1, 0, 0), new Direction3D(-1, 0, 0));
        AssertMaps(aboutMinusY, new Vector3D(0, 1, 0), new Vector3D(0, 1, 0));
        AssertMaps(aboutMinusY, new Vector3D(0, 0, 1), new Vector3D(0, 0, -1));

        // And over random directions it is OCCT's quaternion's half turn.
        var random = new Random(2);
        for (int i = 0; i < 1000; i++)
        {
            Direction3D from = RandomDirection(random);
            Direction3D to = from.Reversed();
            Transform3D mine = Transform3D.Rotation(from, to);
            Transform3D occt = Transform3D.Rotation(new Quaternion3(new Vector3D(from), new Vector3D(to)));
            Assert.True(Error(mine, from, to) <= 1e-15);
            foreach (Vector3D e in Basis())
            {
                Assert.True((e.Transformed(mine) - e.Transformed(occt)).Magnitude <= 1e-15);
            }
        }
    }

    [Fact]
    public void Nearly_opposite_directions_never_take_the_rule_for_opposite_ones()
    {
        // 1e-17 off opposite in Y: the shortest arc is about Z, so Y is reversed; OCCT's rule (about -Y) would keep it.
        var from = new Direction3D(1, 0, 0);
        var to = new Direction3D(-1, 1e-17, 0);
        Transform3D r = Transform3D.Rotation(from, to);
        Assert.True(Error(r, from, to) <= 1e-15);
        AssertMaps(r, new Vector3D(0, 1, 0), new Vector3D(0, -1, 0));
        AssertMaps(r, new Vector3D(0, 0, 1), new Vector3D(0, 0, 1));
    }

    [Fact]
    public void The_axis_given_for_opposite_directions_is_made_perpendicular_and_used_only_for_them()
    {
        var from = new Direction3D(1, 0, 0);
        Transform3D r = Transform3D.Rotation(from, from.Reversed(), new Direction3D(1, 1, 0));
        AssertMaps(r, new Vector3D(1, 0, 0), new Vector3D(-1, 0, 0));
        AssertMaps(r, new Vector3D(0, 1, 0), new Vector3D(0, 1, 0));
        AssertMaps(r, new Vector3D(0, 0, 1), new Vector3D(0, 0, -1));

        var random = new Random(3);
        for (int i = 0; i < 1000; i++)
        {
            Direction3D a = RandomDirection(random), b = RandomDirection(random), about = RandomDirection(random);
            Transform3D two = Transform3D.Rotation(a, b);
            Transform3D three = Transform3D.Rotation(a, b, about);
            foreach (Vector3D e in Basis())
            {
                Assert.Equal(e.Transformed(two), e.Transformed(three));
            }

            Transform3D half = Transform3D.Rotation(a, a.Reversed(), about);
            Assert.True(Error(half, a, a.Reversed()) <= 1e-15, $"half turn: {Error(half, a, a.Reversed()):R}");
            // The axis: about made perpendicular to a (twice, as the code does), as a unit vector.
            var u = new Vector3D(a);
            var w = new Vector3D(about);
            w -= w.Dot(u) * u;
            w -= w.Dot(u) * u;
            w = w.Normalized();
            double moved = (w.Transformed(half) - w).Magnitude;
            Assert.True(moved <= 4e-15, $"the axis moved by {moved:R}");
        }
    }

    [Fact]
    public void An_axis_parallel_or_opposite_to_from_is_refused()
    {
        var from = new Direction3D(0.6, 0, 0.8);
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(from, from.Reversed(), from));
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(from, from.Reversed(), from.Reversed()));
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(from, new Direction3D(0, 1, 0), from));
    }

    [Fact]
    public void A_default_direction_is_refused_not_turned_by_the_identity()
    {
        Direction3D zero = default, x = new(1, 0, 0), y = new(0, 1, 0);
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(zero, x));
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(x, zero));
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(zero, x, y));
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(x, zero, y));
        KernelAssert.Throws<ArgumentException>(() => Transform3D.Rotation(x, x.Reversed(), zero));
        KernelAssert.Throws<ArgumentException>(() => Placement.Rotation(zero, x));
        KernelAssert.Throws<ArgumentException>(() => Placement.Rotation(x, zero));
    }

    [Fact]
    public void The_placement_is_the_transformation_as_a_placement()
    {
        var random = new Random(4);
        for (int i = 0; i < 1000; i++)
        {
            Direction3D a = RandomDirection(random), b = i % 10 == 0 ? RandomDirection(random).Reversed() : RandomDirection(random);
            if (i % 7 == 0)
            {
                b = a.Reversed();
            }

            Transform3D t = Transform3D.Rotation(a, b);
            Transform3D p = Placement.Rotation(a, b).Transform;
            Transform3D q = Placement.FromTransform(t).Transform;
            foreach (Vector3D e in Basis())
            {
                Assert.Equal(e.Transformed(t), e.Transformed(p));
                Assert.Equal(e.Transformed(q), e.Transformed(p));
            }
        }
    }

    // The pairs, twelve kinds in turn: random; near parallel or opposite at 1e-12 to 1e-3 rad; exactly parallel or
    // opposite; axis-aligned directions with one component of the other perturbed; to = -from perturbed in one component;
    // components of very different sizes; and the ones review 1 found missing: to = -from with one component (often a
    // tiny one) nudged by 1 to 50 ulps, which the constructor renormalizes when the norm moves; a component of 1e-20 or
    // 1e-26 nudged; and -from (or from) moved by 1e-0 to 1e-320, renormalized, so |from + to| runs down to subnormal.
    private static (Direction3D From, Direction3D To, string Kind) Pair(Random random, int i)
    {
        switch (i % 12)
        {
            case 8:
            {
                Direction3D from = Spread(random, -(30 + 290 * random.NextDouble()));
                var t = new[] { -from.X, -from.Y, -from.Z };
                int j = random.Next(3);
                for (int n = 1 + random.Next(50); n > 0; n--)
                {
                    t[j] = random.Next(2) == 0 ? Math.BitIncrement(t[j]) : Math.BitDecrement(t[j]);
                }

                return (from, new Direction3D(t[0], t[1], t[2]), "-from nudged by ulps");
            }

            case 9:
            {
                double tiny = random.Next(2) == 0 ? 1e-20 : 1e-26;
                double a = 2 * Math.PI * random.NextDouble();
                var from = new Direction3D(Math.Cos(a), Math.Sin(a), (random.Next(2) == 0 ? 1 : -1) * tiny);
                var t = new[] { -from.X, -from.Y, -from.Z };
                int j = random.Next(3);
                for (int n = 1 + random.Next(50); n > 0; n--)
                {
                    t[j] = Math.BitIncrement(t[j]);
                }

                return (from, new Direction3D(t[0], t[1], t[2]), "a tiny component, nudged");
            }

            case 10:
            case 11:
            {
                Direction3D from = Spread(random, -30 * random.NextDouble());
                var p = new Vector3D(RandomDirection(random)).Cross(new Vector3D(from));
                double sign = i % 12 == 10 ? -1.0 : 1.0;
                if (p.Magnitude < 1e-3)
                {
                    return (from, sign < 0 ? from.Reversed() : from, "moved, degenerate");
                }

                p = p.Normalized();
                double delta = Math.Pow(10, -320 * random.NextDouble());
                return (from, new Direction3D(sign * from.X + delta * p.X, sign * from.Y + delta * p.Y, sign * from.Z + delta * p.Z),
                    sign < 0 ? "-from moved by 1e-0..1e-320" : "from moved by 1e-0..1e-320");
            }

            case 0:
                return (RandomDirection(random), RandomDirection(random), "random");
            case 1:
            {
                Direction3D from = RandomDirection(random);
                return (from, Turned(from, random), "near parallel");
            }

            case 2:
            {
                Direction3D from = RandomDirection(random);
                return (from, Turned(from.Reversed(), random), "near opposite");
            }

            case 3:
            {
                Direction3D from = RandomDirection(random);
                return (from, random.Next(2) == 0 ? from : from.Reversed(), "exactly parallel or opposite");
            }

            case 4:
            case 5:
            {
                // Axis-aligned from; to = ±from with one other component set to ±1e-12..1e-3 (or a tiny 1e-300..1e-13).
                int axis = random.Next(3);
                double sign = random.Next(2) == 0 ? 1.0 : -1.0;
                var f = new double[3];
                f[axis] = sign;
                var t = new double[3];
                t[axis] = (i % 12 == 4 ? -1.0 : 1.0) * sign;
                int other = (axis + 1 + random.Next(2)) % 3;
                double exponent = random.Next(4) == 0 ? -300 + 287 * random.NextDouble() : -12 + 9 * random.NextDouble();
                t[other] = (random.Next(2) == 0 ? 1.0 : -1.0) * Math.Pow(10, exponent);
                return (new Direction3D(f[0], f[1], f[2]), new Direction3D(t[0], t[1], t[2]),
                    i % 12 == 4 ? "axis-aligned, one component off opposite" : "axis-aligned, one component off parallel");
            }

            case 6:
            {
                // Both general, to perturbed in one component only.
                Direction3D from = RandomDirection(random);
                var t = new[] { -from.X, -from.Y, -from.Z };
                t[random.Next(3)] += (random.Next(2) == 0 ? 1.0 : -1.0) * Math.Pow(10, -12 + 9 * random.NextDouble());
                return (from, new Direction3D(t[0], t[1], t[2]), "one component off opposite");
            }

            default:
            {
                // Directions with components of very different sizes.
                Direction3D from = new(1.0, Math.Pow(10, -16 * random.NextDouble()), Math.Pow(10, -16 * random.NextDouble()));
                return (from, Turned(from.Reversed(), random), "uneven, near opposite");
            }
        }
    }

    // A direction with one component 0.1 to 1.1 and the others 10^minExponent to 1 in size, either sign
    private static Direction3D Spread(Random random, double minExponent)
    {
        double Sign() => random.Next(2) == 0 ? 1.0 : -1.0;
        var c = new[] { Sign() * Math.Pow(10, minExponent * random.NextDouble()), Sign() * Math.Pow(10, minExponent * random.NextDouble()),
                        Sign() * Math.Pow(10, minExponent * random.NextDouble()) };
        c[random.Next(3)] = Sign() * (0.1 + random.NextDouble());
        return new Direction3D(c[0], c[1], c[2]);
    }

    // d turned by 1e-12..1e-3 rad about a random axis perpendicular to it.
    private static Direction3D Turned(Direction3D d, Random random)
    {
        var v = new Vector3D(d);
        Vector3D p = new Vector3D(RandomDirection(random)).Cross(v);
        if (p.Magnitude < 1e-3)
        {
            return d;
        }

        p = p.Normalized();
        double angle = Math.Pow(10, -12 + 9 * random.NextDouble());
        Vector3D w = Math.Cos(angle) * v + Math.Sin(angle) * p;
        return new Direction3D(w.X, w.Y, w.Z);
    }

    private static Direction3D RandomDirection(Random random)
    {
        while (true)
        {
            double x = 2 * random.NextDouble() - 1, y = 2 * random.NextDouble() - 1, z = 2 * random.NextDouble() - 1;
            double n = x * x + y * y + z * z;
            if (n is > 1e-6 and <= 1.0)
            {
                return new Direction3D(x, y, z);
            }
        }
    }

    private static double Error(in Transform3D r, Direction3D from, Direction3D to)
        => (new Vector3D(from).Transformed(r) - new Vector3D(to)).Magnitude;

    private static Vector3D[] Basis() => [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];

    private static (double Orthonormal, double Determinant) Orthonormality(Transform3D r)
    {
        Vector3D[] c = [.. Basis().Select(e => e.Transformed(r))];
        double worst = 0.0;
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                worst = Math.Max(worst, Math.Abs(c[i].Dot(c[j]) - (i == j ? 1.0 : 0.0)));
            }
        }

        return (worst, Math.Abs(c[0].Dot(c[1].Cross(c[2])) - 1.0));
    }

    private static void AssertMaps(in Transform3D r, Vector3D v, Vector3D expected)
        => Assert.True((v.Transformed(r) - expected).Magnitude <= 1e-15, $"{v} -> {v.Transformed(r)}, not {expected}");

    private static string Show(Direction3D d) => FormattableString.Invariant($"({d.X:R}, {d.Y:R}, {d.Z:R})");
}
