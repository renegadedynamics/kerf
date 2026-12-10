// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.Foundation.Tests;

/// <summary>
/// <see cref="Transform3D.Rotation(in Direction3D, in Direction3D)"/> (decision 67002): the halfway-direction form turns
/// <c>from</c> onto <c>to</c> to an ulp or two everywhere, including within 1e-12 rad of opposite, where OCCT's
/// quaternion (<c>gp_Quaternion::SetRotation</c>) loses up to the angle itself. Only exactly opposite directions take
/// OCCT's rule.
/// </summary>
public class RotationBetweenDirectionsTests(ITestOutputHelper output)
{
    private const int Pairs = 100_000;

    [Fact]
    public void A_seeded_sweep_turns_from_onto_to_to_an_ulp_and_OCCTs_form_is_measured()
    {
        var random = new Random(67002);
        double worstMine = 0.0, worstOcct = 0.0, worstOrthonormal = 0.0, worstDeterminant = 0.0;
        string worstMineCase = "", worstOcctCase = "";
        for (int i = 0; i < Pairs; i++)
        {
            (Direction3D from, Direction3D to, string kind) = Pair(random, i);
            Transform3D mine = Transform3D.Rotation(from, to);
            Transform3D occt = Transform3D.Rotation(new Quaternion3(new Vector3D(from), new Vector3D(to)));

            double errorMine = Error(mine, from, to);
            double errorOcct = Error(occt, from, to);
            if (errorMine > worstMine)
            {
                worstMine = errorMine;
                worstMineCase = $"{kind} {Show(from)} -> {Show(to)}";
            }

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

        output.WriteLine($"worst |R·from - to| over {Pairs} pairs: halfway form {worstMine:R} ({worstMineCase})");
        output.WriteLine($"worst |R·from - to| over {Pairs} pairs: OCCT's form {worstOcct:R} ({worstOcctCase})");
        output.WriteLine($"worst |RᵀR - I| {worstOrthonormal:R}, worst |det R - 1| {worstDeterminant:R}");
        Assert.True(worstMine <= 1e-15, $"halfway form: {worstMine:R} at {worstMineCase}");
        // Measured through the transformed basis, so the measure itself rounds: a few ulps.
        Assert.True(worstOrthonormal <= 4e-15, $"orthonormality: {worstOrthonormal:R}");
        Assert.True(worstDeterminant <= 4e-15, $"determinant: {worstDeterminant:R}");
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

    // The pairs: a fifth random, the rest near parallel or opposite at 1e-12 to 1e-3 rad, exactly parallel or opposite,
    // and axis-aligned directions with one component of the other perturbed (components of very different sizes).
    private static (Direction3D From, Direction3D To, string Kind) Pair(Random random, int i)
    {
        switch (i % 8)
        {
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
                t[axis] = (i % 8 == 4 ? -1.0 : 1.0) * sign;
                int other = (axis + 1 + random.Next(2)) % 3;
                double exponent = random.Next(4) == 0 ? -300 + 287 * random.NextDouble() : -12 + 9 * random.NextDouble();
                t[other] = (random.Next(2) == 0 ? 1.0 : -1.0) * Math.Pow(10, exponent);
                return (new Direction3D(f[0], f[1], f[2]), new Direction3D(t[0], t[1], t[2]),
                    i % 8 == 4 ? "axis-aligned, one component off opposite" : "axis-aligned, one component off parallel");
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
