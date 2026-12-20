// Decision 99001: the loft fold proof's tips, caps and creases bound their rounding rigorously. Their numbers checked
// against exact rational arithmetic (the tips' directions, the chords' distances), and the proofs attacked the ways a
// reviewer would: tips, caps on a column closed to a point, creases that cross and that clear, each at scales 1e-3 and
// 1e3 and 1e6 from the origin, where every outcome must be the one at the origin, at scale 1.
namespace Kerf.Modeling.Tests.Topology;

using System.Numerics;
using Kerf.Construction;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class LoftFoldRigourTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private readonly record struct R(BigInteger N, BigInteger D)
    {
        public static R Of(double x)
        {
            if (x == 0)
                return new R(0, 1);
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exponent = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exponent == 0)
                exponent = 1;
            else
                mantissa |= 1L << 52;
            exponent -= 1075;
            BigInteger n = bits < 0 ? -mantissa : mantissa;
            return exponent >= 0 ? new R(n << exponent, 1) : new R(n, BigInteger.One << -exponent);
        }

        private static R Reduced(BigInteger n, BigInteger d)
        {
            if (d.Sign < 0)
                (n, d) = (-n, -d);
            var g = BigInteger.GreatestCommonDivisor(n, d);
            return g.IsOne || g.IsZero ? new R(n, d) : new R(n / g, d / g);
        }
        public static R operator +(R a, R b) => Reduced((a.N * b.D) + (b.N * a.D), a.D * b.D);
        public static R operator -(R a, R b) => Reduced((a.N * b.D) - (b.N * a.D), a.D * b.D);
        public static R operator *(R a, R b) => Reduced(a.N * b.N, a.D * b.D);
        public static R operator /(R a, R b) => Reduced(a.N * b.D, a.D * b.N);
        public int Sign => N.Sign;
        public static bool operator <=(R a, R b) => (a - b).Sign <= 0;
        public static bool operator >=(R a, R b) => (a - b).Sign >= 0;

        public double Distance(double x)
        {
            var d = this - Of(x);
            if (d.N.IsZero)
                return 0;
            long shift = 80 - ((long)BigInteger.Abs(d.N).GetBitLength() - (long)d.D.GetBitLength());
            BigInteger q = shift >= 0 ? (d.N << (int)shift) / d.D : d.N / (d.D << (int)-shift);
            return Math.Abs((double)q * Math.Pow(2, -shift));
        }
    }

    // ---- The tips' directions, against exact arithmetic ----

    [Theory]
    [InlineData(3, 3, 0.0, 10.0, false, 1, false)]
    [InlineData(3, 3, 0.0, 10.0, true, 2, true)]
    [InlineData(3, 2, 1e6, 1.0, true, 3, true)]
    [InlineData(5, 4, 1e3, 1e-3, true, 4, false)]
    [InlineData(2, 5, 1e4, 3.0, false, 5, true)]
    public void Each_direction_from_a_tip_is_within_its_bound_of_the_exact(int p, int q, double at, double spread, bool rational, int seed, bool reaches)
    {
        var random = new Random(seed);
        var tip = new Point3D(at + 0.3 * spread, at - 0.2 * spread, at + 0.1 * spread);
        var poles = new H4[p + 1, q + 1];
        double scale = Math.Max(Math.Abs(tip.X), Math.Max(Math.Abs(tip.Y), Math.Abs(tip.Z)));
        for (int i = 0; i <= p; i++)
            for (int j = 0; j <= q; j++)
            {
                var point = reaches && j == q ? tip : new Point3D(at + spread * (random.NextDouble() - 0.5), at + spread * (random.NextDouble() - 0.5), at + spread * (random.NextDouble() - 0.5));
                scale = Math.Max(scale, Math.Max(Math.Abs(point.X), Math.Max(Math.Abs(point.Y), Math.Abs(point.Z))));
                poles[i, j] = H4.Of(point, rational ? Math.Pow(2, random.Next(-10, 11)) * (1 + random.NextDouble()) : 1);
            }
        // The poles' own bound: as decision 98205 carries one, here a few hundred ulps
        const double error = 1e-13;
        var (vectors, errors) = ControlledLoft.DirectionsOf(poles, error, scale * (1 + 1e-15), tip, reaches);
        // The exact poles within ρ of those given (relative to their weights): moved by that, each coordinate, and the
        // exact X − W·T compared; also the poles as given (the bound's own rounding share)
        double worst = 0;
        int k = 0;
        for (int i = 0; i <= p; i++)
            for (int j = 0; j <= q; j++)
            {
                if (reaches && j == q)
                    continue;
                var h = poles[i, j];
                var exact = new[] { R.Of(h.X) - R.Of(h.W) * R.Of(tip.X), R.Of(h.Y) - R.Of(h.W) * R.Of(tip.Y), R.Of(h.Z) - R.Of(h.W) * R.Of(tip.Z) };
                var v = vectors[k];
                var off = Math.Max(exact[0].Distance(v.X), Math.Max(exact[1].Distance(v.Y), exact[2].Distance(v.Z)));
                // The poles' share alone, ρ·S·W + ρ·W·|T| per coordinate, must leave room for the rounding found
                var poleShare = error * h.W * (scale + Math.Max(Math.Abs(tip.X), Math.Max(Math.Abs(tip.Y), Math.Abs(tip.Z))));
                Assert.True(off + poleShare <= errors[k] * (1 + 1e-12), $"vector {k}: {off:G3} off and {poleShare:G3} for the poles, past its bound {errors[k]:G3}");
                worst = Math.Max(worst, off / Math.Max(errors[k] - poleShare, double.Epsilon));
                k++;
            }
        Assert.Equal(vectors.Length, k);
        output.WriteLine($"worst rounding {worst:G3} of the room the bound leaves it");
    }

    // ---- The cap outline's distances, against exact arithmetic ----

    [Fact]
    public void A_chords_distance_bounds_hold_the_exact_distance()
    {
        var random = new Random(7);
        double worstLow = 0, worstHigh = 0;
        foreach (var at in new[] { 0.0, 1e3, 1e6 })
            foreach (var size in new[] { 1e-3, 1.0, 1e3 })
                for (int n = 0; n < 400; n++)
                {
                    double R0() => at + size * (random.NextDouble() - 0.5);
                    var (ax, ay, bx, by) = (R0(), R0(), R0(), R0());
                    // Some chords tiny, some points near the chord, some beyond its ends
                    if (n % 7 == 0)
                        (bx, by) = (ax + 1e-12 * size, ay - 3e-13 * size);
                    var p = n % 3 == 0
                        ? (X: ax + (bx - ax) * 0.37 + 1e-11 * size, Y: ay + (by - ay) * 0.37)
                        : (X: R0(), Y: R0());
                    var (low, high) = ControlledLoft.ChordDistanceOf(p, ax, ay, bx, by);
                    var exact = ExactSquared(p, ax, ay, bx, by);
                    Assert.True(R.Of(low) * R.Of(low) <= exact, $"low {low:R} past the exact at {at}, {size}");
                    Assert.True(R.Of(high) * R.Of(high) >= exact, $"high {high:R} under the exact at {at}, {size}");
                    var d = Math.Sqrt(exact.Distance(0));
                    if (d > 0)
                        (worstLow, worstHigh) = (Math.Max(worstLow, (d - low) / d), Math.Max(worstHigh, (high - d) / d));
                }
        output.WriteLine($"relative slack: below {worstLow:G3}, above {worstHigh:G3}");
    }

    private static R ExactSquared((double X, double Y) p, double ax, double ay, double bx, double by)
    {
        var (gx, gy) = (R.Of(bx) - R.Of(ax), R.Of(by) - R.Of(ay));
        var (dx, dy) = (R.Of(p.X) - R.Of(ax), R.Of(p.Y) - R.Of(ay));
        var gg = gx * gx + gy * gy;
        var t = gg.Sign == 0 ? new R(0, 1) : (dx * gx + dy * gy) / gg;
        if (t.Sign < 0)
            t = new R(0, 1);
        if (t >= new R(1, 1))
            t = new R(1, 1);
        var (cx, cy) = (dx - t * gx, dy - t * gy);
        return cx * cx + cy * cy;
    }

    // ---- The proofs attacked at other scales and far from the origin ----

    private readonly record struct Place(double Scale, double Offset)
    {
        public Point3D Of(double x, double y, double z) => new(Offset + Scale * x, Offset + Scale * y, Offset + Scale * z);
    }

    private static Wire Circle(Place at, double r, double z, Vector3D? normal = null, Point3D? centre = null)
    {
        var n = normal ?? new Vector3D(0, 0, 1);
        var c = centre ?? new Point3D(0, 0, z);
        var x = Math.Abs(n.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x = (x - n * x.Dot(n)).Normalized();
        return ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(at.Of(c.X, c.Y, c.Z), x, n), r * at.Scale)).Value]).Value;
    }

    private static Wire Square(Place at, double side, double z) =>
        ShapeFactory.Polygon([at.Of(side / 2, side / 2, z), at.Of(-side / 2, side / 2, z), at.Of(-side / 2, -side / 2, z), at.Of(side / 2, -side / 2, z)], closed: true).Value;

    private static Shape Tip(Place at, double x, double y, double z) => ShapeFactory.VertexAt(at.Of(x, y, z));

    private static bool Refused(string outcome) =>
        outcome == ConstructionDiagnostics.LoftFolds.ToString() || outcome == ModelingDiagnostics.LoftNotProved.ToString();

    // Each case's outcome: built, or the code it is refused with
    private static string Outcome(Result<LoftedPart> made) => made.IsSuccess ? (((Shape)made.Value.Part.Solids().Single()).IsValid ? "built" : "invalid") : made.Error!.Code.ToString();

    private static IEnumerable<(string Name, Func<Place, Result<LoftedPart>> Make)> Cases()
    {
        yield return ("cone", at => Loft(new Shape[] { Circle(at, 10, 0), Tip(at, 0, 0, 10) }));
        yield return ("cone, tip first", at => Loft(new Shape[] { Tip(at, 0, 0, -10), Circle(at, 10, 0) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }));
        yield return ("lens", at => Loft(new Shape[] { Tip(at, 0, 0, -10), Circle(at, 10, 0), Tip(at, 0, 0, 10) }));
        yield return ("pyramid", at => Loft(new Shape[] { Square(at, 20, 0), Tip(at, 0, 0, 8) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }));
        yield return ("low nose", at => Loft(new Shape[] { Circle(at, 10, 0), Tip(at, 8, 0, 2) }, new ModelLoftOptions { End = new SectionCondition.Perpendicular(3) }));
        yield return ("nose", at => Loft(new Shape[] { Circle(at, 10, 0), Tip(at, 5, 0, 3) }, new ModelLoftOptions { End = new SectionCondition.Perpendicular() }));
        yield return ("dips under its cap", at => Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 4, 0.3), Circle(at, 4, 10) }));
        yield return ("gentle", at => Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 8, 5), Circle(at, 8, 10) }));
        var axis = new Vector3D(5, 0, 3).Normalized();
        yield return ("small tilted end", at => Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 0.5, 0, axis, new Point3D(5, 0, 3)) }, new ModelLoftOptions { End = new SectionCondition.Perpendicular() }));
        yield return ("folds back at a crease", at => Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 10, 10), Circle(at, 10, 5) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }));
        yield return ("crease, turned and clear", at => Loft(new Shape[] { Circle(at, 10, 0), Circle(at, 14, 10), Circle(at, 10, 20) }, new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }));
        yield return ("corner closed to a point", at => Loft(new Shape[] { Square(at, 16, 0), Square(at, 16, 20) }, new ModelLoftOptions
        {
            Seams = [new SectionPoint.Vertex(0), new SectionPoint.Vertex(0)],
            Connectors = [new LoftConnector(0, new SectionPoint.Vertex(1), new SectionPoint.Vertex(1)), new LoftConnector(0, new SectionPoint.Vertex(1), new SectionPoint.Vertex(2))],
        }));
    }

    public static IEnumerable<object[]> Places() =>
        [[1e-3, 0.0], [1e3, 0.0], [1.0, 1e6], [1e-3, 1e3]];

    [Theory]
    [MemberData(nameof(Places))]
    public void Tips_caps_and_creases_decide_alike_at_every_scale_and_far_from_the_origin(double scale, double offset)
    {
        var failures = new List<string>();
        foreach (var (name, make) in Cases())
        {
            var home = Outcome(make(new Place(1, 0)));
            var there = Outcome(make(new Place(scale, offset)));
            output.WriteLine($"{name}: {home} at the origin, {there} at scale {scale:G3}, {offset:G3} out");
            // A fold refused as found at the origin may be refused as not proved far out, where the sampled test that finds
            // it reads derivatives to 1e-10 of the size: refused either way, loud; built against refused is the failure
            if (home != there && !(Refused(home) && Refused(there)))
                failures.Add($"{name}: {home} at the origin but {there} at scale {scale:G3}, {offset:G3} out");
        }
        Assert.True(failures.Count == 0, string.Join("; ", failures));
    }

    [Fact]
    public void At_the_origin_each_case_is_what_its_own_tests_say()
    {
        var expected = new Dictionary<string, string>
        {
            ["cone"] = "built", ["cone, tip first"] = "built", ["lens"] = "built", ["pyramid"] = "built", ["nose"] = "built",
            ["gentle"] = "built", ["crease, turned and clear"] = "built", ["corner closed to a point"] = "built",
            ["dips under its cap"] = ConstructionDiagnostics.LoftFolds.ToString(),
            ["folds back at a crease"] = ConstructionDiagnostics.LoftFolds.ToString(),
        };
        foreach (var (name, make) in Cases())
        {
            var outcome = Outcome(make(new Place(1, 0)));
            output.WriteLine($"{name}: {outcome}");
            if (expected.TryGetValue(name, out var want))
                Assert.True(want == outcome, $"{name}: {outcome}, not {want}");
            else
                Assert.NotEqual("invalid", outcome);
        }
    }
}
