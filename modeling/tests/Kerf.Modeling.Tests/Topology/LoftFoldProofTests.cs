// FOLDPROOF (decisions 3047 to 3049): the loft's fold check on faces of high degree, as exact pairing makes
// them (ITEM24, decision 3075). The check keeps each patch's box and halves once it has made them, and finds its
// binomials in a table; it must still refuse every face that folds, pinches or runs into itself, at the degrees the
// composition makes, rational or not, and still prove the faces that don't.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class LoftFoldProofTests
{
    // A map bent hard but increasing, u − s·sin(2πu)/2π, through its nodes: the kind exact pairing makes
    private static LoftMap Bent(int spans = 16, double strength = 0.9)
    {
        var nodes = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var values = nodes.Select(u => u - strength * Math.Sin(2 * Math.PI * u) / (2 * Math.PI)).ToArray();
        return LoftMap.Interpolating(nodes, values)!;
    }

    // A map that turns back between its nodes (0.5 then 0.3): composed with it, a curve runs back over itself
    private static LoftMap Back() => LoftMap.Interpolating([0, 0.25, 0.5, 0.75, 1], [0, 0.5, 0.3, 0.7, 1])!;

    // A map that stops: flat across its middle nodes, so the curve composed with it has no speed somewhere there
    private static LoftMap Stalled() => LoftMap.Interpolating([0, 0.25, 0.5, 0.75, 1], [0, 0.45, 0.45, 0.55, 1])!;

    // Single Bézier spans (a composition needs no inverse of the map then, so a map that turns back composes too)
    private static HCurve Curve(string name) => name switch
    {
        "cubic" => new HCurve(3, [0, 0, 0, 0, 1, 1, 1, 1], [.. new[] { (0.0, 0.0), (4, 6), (9, 5), (14, 1) }.Select(p => H4.Of(new Point3D(p.Item1, p.Item2, 0), 1))]),
        // A quarter circle: weights 1, cos 45°, 1
        "rational quadratic" => new HCurve(2, [0, 0, 0, 1, 1, 1], [H4.Of(new Point3D(10, 0, 0), 1), H4.Of(new Point3D(10, 10, 0), Math.Sqrt(0.5)), H4.Of(new Point3D(0, 10, 0), 1)]),
        "rational quartic" => new HCurve(4, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [H4.Of(new Point3D(5, 0, 0), 1), H4.Of(new Point3D(5, 4, 0), 0.8), H4.Of(new Point3D(1, 6, 0), 1.1), H4.Of(new Point3D(-4, 4, 0), 0.7), H4.Of(new Point3D(-5, 0, 0), 1)]),
        // A cubic that loops, crossing itself at t ≈ 0.1725 and 0.827 (at about (4, 3.43))
        "loop" => new HCurve(3, [0, 0, 0, 0, 1, 1, 1, 1], [.. new[] { (0.0, 0.0), (12, 8), (-4, 8), (8, 0) }.Select(p => H4.Of(new Point3D(p.Item1, p.Item2, 0), 1))]),
        _ => throw new ArgumentException(name),
    };

    // The curve swept 5 along z (a ruled face, degree 1 along it), or bent along z as a cubic that leans out and back, its
    // poles each moved in their own plane so the face stays the curve's at every height
    private static (Point3D At, bool Crossing, bool Unproved)? Check(HCurve curve, bool cubicAlong = false)
    {
        var heights = cubicAlong ? new[] { 0.0, 2, 4, 6 } : [0.0, 5];
        var lean = cubicAlong ? new[] { 0.0, 1.5, 1.5, 0 } : [0.0, 0];
        var grid = new H4[curve.Poles.Length, heights.Length];
        for (int i = 0; i < curve.Poles.Length; i++)
            for (int m = 0; m < heights.Length; m++)
            {
                var h = curve.Poles[i];
                grid[i, m] = new H4(h.X + h.W * lean[m], h.Y, h.Z + h.W * heights[m], h.W);
            }
        var along = cubicAlong ? new LoftBasis(3, [0, 0, 0, 0, 1, 1, 1, 1]) : new LoftBasis(1, [0, 0, 1, 1]);
        return ControlledLoft.FoldsOf(grid, curve.Basis, along);
    }

    private static HCurve Composed(HCurve curve, LoftMap map)
    {
        var composed = LoftReparametrizationTests.Exact(curve, map);
        Assert.Equal(3 * curve.Degree, composed.Degree);
        return composed;
    }

    public static TheoryData<string, bool> Smooth => new()
    {
        { "cubic", false }, { "cubic", true }, { "rational quadratic", false }, { "rational quadratic", true },
        { "rational quartic", false }, { "rational quartic", true },
    };

    [Theory]
    [MemberData(nameof(Smooth))]
    public void A_face_composed_with_an_increasing_map_is_proved_free_of_folds(string name, bool cubicAlong)
    {
        // Degree 6 to 12 across, 16 spans and more: the faces exact pairing makes
        var face = Composed(Curve(name), Bent());
        Assert.True(face.Poles.Length > 16 * face.Degree / 2);
        Assert.Null(Check(face, cubicAlong));
    }

    [Theory]
    [MemberData(nameof(Smooth))]
    public void A_face_that_runs_back_over_itself_is_refused(string name, bool cubicAlong)
    {
        // The map turns back, so the face folds over onto itself where it does: its normal vanishes and turns over there
        var map = Back();
        Assert.False(map.Increasing);
        var found = Check(Composed(Curve(name), map), cubicAlong);
        Assert.NotNull(found);
        Assert.False(found.Value.Crossing);
    }

    [Theory]
    [MemberData(nameof(Smooth))]
    public void A_face_whose_curve_stops_is_refused(string name, bool cubicAlong)
    {
        var map = Stalled();
        Assert.False(map.Increasing);
        Assert.NotNull(Check(Composed(Curve(name), map), cubicAlong));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_face_that_runs_into_itself_is_refused_as_crossing(bool cubicAlong)
    {
        // The looped cubic, composed with an increasing map: its normal never vanishes, but the face passes through
        // itself along the loop's crossing; the two parts lie in spans that don't touch. Refused as crossing there (shown,
        // or only not shown apart: the loft refuses either)
        var found = Check(Composed(Curve("loop"), Bent()), cubicAlong);
        Assert.NotNull(found);
        Assert.True(found.Value.Crossing);
        Assert.InRange(Math.Abs(found.Value.At.X - 4), 0, 0.5);
        Assert.InRange(Math.Abs(found.Value.At.Y - 3.43), 0, 0.5);
    }

    [Fact]
    public void The_loop_uncomposed_is_refused_as_crossing_too()
    {
        // The same face at degree 3 (the check as it always ran on it), cut into spans so its crossing parts don't touch
        var loop = Curve("loop");
        loop.InsertKnots([0.1, 0.3, 0.5, 0.7, 0.9]);
        var found = Check(loop);
        Assert.NotNull(found);
        Assert.True(found.Value.Crossing);
    }

    [Theory]
    [InlineData("cubic", false)]
    [InlineData("cubic", true)]
    [InlineData("rational quartic", false)]
    [InlineData("rational quartic", true)]
    public void A_face_with_a_sliver_of_a_span_is_proved_one_to_one_across_it(string name, bool cubicAlong)
    {
        // Two knots 1e-10 apart, as where two sections' knots nearly coincide in a merged knot vector (decision 92001): the
        // spans either side of the sliver don't touch, yet lie far nearer than the search's boxes can part, so the face was
        // not proved. The face is one-to-one over the three spans together (its S_u and S_v cones there well apart)
        var curve = Curve(name);
        curve.InsertKnots([0.37, 0.37 + 1e-10]);
        Assert.Null(Check(curve, cubicAlong));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_face_that_runs_into_itself_beside_slivers_is_still_refused(bool cubicAlong)
    {
        // The looped cubic with slivers of spans beside both parts of its crossing (t ≈ 0.1725 and 0.827) and between:
        // the face is not one-to-one over any rectangle that holds both parts, so the joined proof never passes it
        var loop = Curve("loop");
        loop.InsertKnots([0.1, 0.17, 0.17 + 1e-10, 0.5, 0.5 + 1e-10, 0.83, 0.83 + 1e-10, 0.9]);
        var found = Check(loop, cubicAlong);
        Assert.NotNull(found);
        Assert.True(found.Value.Crossing);
        Assert.InRange(Math.Abs(found.Value.At.X - 4), 0, 0.5);
        Assert.InRange(Math.Abs(found.Value.At.Y - 3.43), 0, 0.5);
    }

    // N = 10·(t, 0.3·t·(t − 0.5)²), w = 0.16 + t²: N's spatial control vectors lie within 21° of +x, yet S = N/w crosses
    // itself at t = 0.2 and 0.8, at (10, 0.27). A joined proof whose cones came from N_u alone would pass it (review 1 of
    // decision 92001): S_u's direction is that of N_u·w − N·w_u
    private static HCurve RationalLoop()
    {
        double[] x = [0, 1.0 / 3, 2.0 / 3, 1], y = [0, 0.025, -0.05, 0.075], w = [0.16, 0.16, 0.16 + 1.0 / 3, 1.16];
        return new HCurve(3, [0, 0, 0, 0, 1, 1, 1, 1], [.. Enumerable.Range(0, 4).Select(i => new H4(10 * x[i], 10 * y[i], 0, w[i]))]);
    }

    [Theory]
    [InlineData(new double[] { 0.1, 0.3, 0.5, 0.7, 0.9 })]
    [InlineData(new double[] { 0.1, 0.2, 0.2 + 1e-10, 0.5, 0.8, 0.8 + 1e-10, 0.9 })]
    [InlineData(new double[] { 0.15, 0.25, 0.25 + 1e-10, 0.4, 0.4 + 1e-10, 0.6, 0.75, 0.75 + 1e-10, 0.85 })]
    public void A_rational_face_whose_numerator_cone_is_narrow_but_which_crosses_itself_is_refused(double[] knots)
    {
        var c = RationalLoop();
        Assert.InRange(c.Evaluate(0.2).Point.DistanceTo(c.Evaluate(0.8).Point), 0, 1e-12);
        c.InsertKnots(knots);
        var found = Check(c);
        Assert.NotNull(found);
        Assert.True(found.Value.Crossing);
    }

    [Theory]
    [InlineData(new double[] { 0.1, 0.3, 0.5, 0.7, 0.9 })]
    [InlineData(new double[] { 0.1, 0.17, 0.17 + 1e-10, 0.5, 0.5 + 1e-10, 0.83, 0.83 + 1e-10, 0.9 })]
    public void A_face_that_crosses_itself_along_the_loft_beside_slivers_is_refused(double[] knots)
    {
        // The looped cubic along v (the loft's way), u a straight segment across: two sheets crossing, u monotone
        var loop = Curve("loop");
        loop.InsertKnots(knots);
        var n = loop.Poles.Length;
        var grid = new H4[2, n];
        for (int m = 0; m < n; m++)
        {
            var p = loop.Poles[m].Point;
            grid[0, m] = H4.Of(new Point3D(0, p.X, p.Y), 1);
            grid[1, m] = H4.Of(new Point3D(5, p.X, p.Y), 1);
        }
        var found = ControlledLoft.FoldsOf(grid, new LoftBasis(1, [0, 0, 1, 1]), loop.Basis);
        Assert.NotNull(found);
        Assert.True(found.Value.Crossing);
    }

    [Fact]
    public void A_face_with_corners_that_crosses_itself_beside_a_sliver_is_refused()
    {
        // A cubic B-spline with triple knots, a polyline in form: right, up-left, then down through the first leg. S_u
        // jumps at the corners, and the crossing's parts lie in spans that don't touch
        Point3D[] corners = [new(0, 0, 0), new(10, 0, 0), new(4, 6, 0), new(6, -4, 0)];
        var poles = new List<H4>();
        for (int s = 0; s < 3; s++)
            for (int k = 0; k < 3; k++)
                poles.Add(H4.Of(corners[s] + (corners[s + 1] - corners[s]) * (k / 3.0), 1));
        poles.Add(H4.Of(corners[3], 1));
        var c = new HCurve(3, [0, 0, 0, 0, 1.0 / 3, 1.0 / 3, 1.0 / 3, 2.0 / 3, 2.0 / 3, 2.0 / 3, 1, 1, 1, 1], [.. poles]);
        c.InsertKnots([0.1, 0.2, 0.25, 0.25 + 1e-10, 0.5, 0.8, 0.9]);
        var found = Check(c);
        Assert.NotNull(found);
        Assert.True(found.Value.Crossing);
    }

    [Theory]
    [InlineData(3, 2)]
    [InlineData(12, 3)]
    public void The_proofs_bound_on_a_rational_patchs_derivatives_is_built_from_their_exact_numerators(int p, int q)
    {
        // A rational patch with weights far from even: the control vectors the proof's cones are taken over must be those of
        // A_u·w − A·w_u and A_v·w − A·w_v (S_u and S_v times w²) exactly, at the degrees exact pairing makes
        var poles = new H4[p + 1, q + 1];
        for (int i = 0; i <= p; i++)
            for (int j = 0; j <= q; j++)
                poles[i, j] = H4.Of(new Point3D(3 * i + Math.Sin(j + i), 2 * j + 0.5 * i * i / p, Math.Cos(i * j)), 0.5 + ((i * 7 + j * 3) % 5) * 0.3);
        foreach (var (s, t) in new[] { (0.0, 0.0), (0.3, 0.7), (0.5, 0.5), (0.91, 0.12), (1.0, 1.0) })
        {
            H4 a = default, au = default, av = default;
            for (int i = 0; i <= p; i++)
                for (int j = 0; j <= q; j++)
                {
                    var (b, db) = Bernstein(p, i, s);
                    var (c, dc) = Bernstein(q, j, t);
                    (a, au, av) = (a + (b * c) * poles[i, j], au + (db * c) * poles[i, j], av + (b * dc) * poles[i, j]);
                }
            Vector3D Numerator(H4 d) => new(d.X * a.W - a.X * d.W, d.Y * a.W - a.Y * d.W, d.Z * a.W - a.Z * d.W);
            foreach (var (inU, expected) in new[] { (true, Numerator(au)), (false, Numerator(av)) })
            {
                var found = ControlledLoft.NumeratorOf(poles, inU, s, t);
                Assert.InRange((found - expected).Magnitude, 0, 1e-9 * (1 + expected.Magnitude));
            }
        }
    }

    // A Bernstein polynomial of a degree and its derivative at t
    private static (double Value, double Derivative) Bernstein(int degree, int i, double t)
    {
        double Of(int n, int k) => k < 0 || k > n ? 0 : Choose(n, k) * Math.Pow(t, k) * Math.Pow(1 - t, n - k);
        return (Of(degree, i), degree * (Of(degree - 1, i - 1) - Of(degree - 1, i)));
    }

    private static double Choose(int n, int k)
    {
        double result = 1;
        for (int i = 1; i <= k; i++)
            result = result * (n - k + i) / i;
        return result;
    }

    [Fact]
    public void Knots_inserted_together_give_the_poles_of_one_insertion_after_another_to_the_bit()
    {
        // Rational, with knots new, repeated and already there, in no order
        var made = new HCurve(3, [0, 0, 0, 0, 0.3, 0.3, 0.55, 1, 1, 1, 1],
            [.. new[] { (0.0, 0.0, 1.0), (2, 5, 0.7), (6, 6, 1.3), (9, 1, 0.9), (12, -3, 1.1), (15, 2, 1), (17, 0, 1) }.Select(p => H4.Of(new Point3D(p.Item1, p.Item2, 0.1 * p.Item1), p.Item3))]);
        double[] knots = [0.7, 0.3, 0.123456789, 0.7, 0.55, 0.9999, 1e-7, 0.3];
        var one = new HCurve(made.Degree, [.. made.Knots], [.. made.Poles]);
        foreach (var u in knots)
            one.InsertKnot(u);
        var together = new HCurve(made.Degree, [.. made.Knots], [.. made.Poles]);
        together.InsertKnots(knots);
        Assert.Equal(one.Knots, together.Knots);
        Assert.Equal(one.Poles.Length, together.Poles.Length);
        for (int i = 0; i < one.Poles.Length; i++)
            Assert.Equal(one.Poles[i], together.Poles[i]);
    }
}
