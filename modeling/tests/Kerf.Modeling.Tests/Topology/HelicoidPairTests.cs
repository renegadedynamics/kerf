// Kernel decision 2750 as the review of it amended: a plane square to a thread's axis was measured by its edges alone, on
// the argument that a whole helicoid's distance has no least inside it; where the helicoid crosses the plane inside it
// without meeting its edges, the edges gave a positive bound that was false. And decision 2752's credit to a search beside
// a thread, and Outcome.Floor, which it reads, checked against known distances.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Engine.Measurement.Distance;
using Kerf.Measurement;
using Kerf.Modeling;

public class HelicoidPairTests
{
    private const double Tolerance = 1e-7;

    // An M8 flank of one turn: ruled between a helix of radius 3.2 at z 0 and one of radius 4 at z 0.4, pitch 1.25; its
    // highest point is the upper helix's end, at z 1.65 and radius 4
    private static Shape Flank() =>
        (Face)global::Kerf.Construction.Sweeps.Ruled(new Helix(1.25, 1.25, 3.2, new Point3D(0, 0, 0)).Edge, new Helix(1.25, 1.25, 4, new Point3D(0, 0, 0.4)).Edge).Value.Shape;

    // An annulus square to the axis at a height, radii 0.5 to 5.9: its edges are two circles far from the flank
    private static Shape Annulus(double z)
    {
        var plane = Frame3D.At(new Point3D(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        return global::Kerf.Construction.ShapeFactory.FromWires(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(plane, 5.9)).Value]).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(plane, 0.5)).Value]).Value], planarOnly: true, fix: true).Value;
    }

    // What the outcome proves no pair nearer than
    private static double Floor(PairNearest.Outcome o) =>
        o.Proven ? PairNearest.FloorOf(o, Tolerance) : o.Lower;

    // A search's limit is no further than either shape's boundary is from the other (its contract: a pair whose nearest is
    // on a boundary is measured there). So the review's pairs are tried as edges, whose boundary is their two ends
    [Theory]
    [InlineData(0.3, 0.9, 0.6, 0.0)]
    [InlineData(0.3, 0.9, 1.3, 0.4)]
    public void A_plane_square_to_the_axis_is_proved_no_further_than_a_helix_that_crosses_it_or_passes_it(double from, double to, double height, double truth)
    {
        // A helix of radius 3.6 from z 'from' to 'to': at 0.6 it crosses the annulus inside it, meeting neither of its
        // circles; at 1.3, 0.4 above its top. The old bound, from the annulus's circles against the whole helix, was positive
        Shape helix = new Helix(1.25, to - from, 3.6, new Point3D(0, 0, from)).Edge;
        Shape annulus = Annulus(height);
        double ends = Math.Min(Math.Abs(height - from), Math.Abs(height - to));
        foreach (double limit in new[] { ends, ends / 2 + truth / 2 })
        {
            PairNearest.Outcome outcome = PairNearest.Search(helix, annulus, limit, Tolerance, 0);
            Assert.True(Floor(outcome) <= truth + 1e-9, $"at {height}, limit {limit}: proved no nearer than {Floor(outcome)}, but it is {truth}");
        }

        Result<DistanceResult> measured = MeasureOperations.Distance(helix, annulus);
        Assert.Equal(truth, measured.Value.Value, 7);
        Assert.True(measured.Value.Value - measured.Value.Uncertainty <= truth + 1e-9);
    }

    [Fact]
    public void A_bolt_cut_aslant_and_a_plane_above_it_are_proved_no_further_than_they_are()
    {
        // The review's case: an M8 bolt cut by a box turned 20°, so its flanks end on the cut's section edges, and an annulus
        // square to the axis 0.4 above its highest point. Every edge of the bolt is proved no further from the annulus than
        // the annulus is above that edge's highest point sampled (each a point of it), searched up to its ends' distance;
        // and the whole is 0.4
        Part bolt = new ThreadFit(8, 1.25).Bolt();
        Part cutter = new Box(30, 30, 20, align: new Alignment(Align.Center, Align.Center, Align.Minimum)).Rotated(Axis3D.XAxis, Angle.FromDegrees(20)).Moved(Placement.Translation(new Vector3D(0, 0, 1.2)));
        Shape cut = bolt.Subtract([cutter.Shape]).Value.Shape;
        double top = cut.Vertices().Max(v => v.Point.Z);
        foreach (Edge e in cut.Edges())
        {
            top = Math.Max(top, Enumerable.Range(0, 201).Max(k => e.PositionAt(k / 200.0).Z));
        }

        double z = top + 0.4;
        Shape annulus = Annulus(z);
        foreach (Edge e in cut.Edges())
        {
            double highest = Enumerable.Range(0, 201).Max(k => e.PositionAt(k / 200.0).Z);
            double ends = z - Math.Max(e.PositionAt(0).Z, e.PositionAt(1).Z);
            PairNearest.Outcome outcome = PairNearest.Search((Shape)e, annulus, ends, Tolerance, 0);
            Assert.True(Floor(outcome) <= z - highest + 1e-9, $"proved no nearer than {Floor(outcome)}, a point of it is {z - highest} away");
        }

        Result<DistanceResult> measured = MeasureOperations.Distance(cut.Solids().Single(), annulus, new DistanceOptions { Parallel = true });
        // The sampled top is a point of the bolt, so the distance is no more than 0.4 above it, and the samples (201 an edge)
        // are close enough that it is no less than 0.4 less 1e-3; the proof never claims more than the figure found
        Assert.InRange(measured.Value.Value, z - top - 1e-3, z - top + 1e-9);
        Assert.True(measured.Value.Value - measured.Value.Uncertainty <= z - top + 1e-9);
    }

    [Fact]
    public void A_plane_beside_a_thread_is_credited_only_with_what_it_proves()
    {
        // Decision 2752: a plane along the axis 10 from it, its nearest point to the flank the flank's outermost (radius 4,
        // at angle 0, which it faces): 6
        var side = Frame3D.At(new Point3D(10, 0, 0), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0));
        Shape wall = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(side))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value;
        // Searched up to the flank's boundary's distance, 6 (its nearest is on its outer helix's middle): proved no nearer
        // than it to the tolerance, by the plane's distance from the flank's strip, and never further
        PairNearest.Outcome outcome = PairNearest.Search(Flank(), wall, 6, Tolerance, 0);
        Assert.True(outcome.Proven);
        Assert.True(Floor(outcome) <= 6 + 1e-9, $"proved no nearer than {Floor(outcome)}");
        Assert.True(6 - Floor(outcome) <= 1e-6, $"the credit wasn't given: {Floor(outcome)}");
    }

    [Fact]
    public void A_search_says_what_its_bounds_proved()
    {
        // Outcome.Floor: a face no screw carries, ruled between curves at z 0 and 1, and a plane at z 5, 4 from it at its
        // upper curve (a boundary). Searched up to limits within that, what its bounds proved is at least the limit less the
        // share (it found nothing nearer). It bounds the pairs inside both that could be the nearest, whatever the limit
        // (decision 2852), so here, where the nearest is on the boundary, it may be further than 4
        Edge a = new Spline([new Point3D(0, 0, 0), new Point3D(2, 1, 0), new Point3D(4, -1, 0)]).Edge;
        Edge b = new Spline([new Point3D(0, 0, 1), new Point3D(2, -1, 1), new Point3D(4, 1, 1)]).Edge;
        Shape ruled = (Face)global::Kerf.Construction.Sweeps.Ruled(a, b).Value.Shape;
        Shape plate = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.At(new Point3D(2, 0, 5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value;
        foreach (double limit in new[] { 2.0, 3.0, 4.0 })
        {
            PairNearest.Outcome outcome = PairNearest.Search(ruled, plate, limit, Tolerance, 0);
            Assert.True(outcome.Proven);
            double floor = PairNearest.FloorOf(outcome, Tolerance);
            Assert.True(floor >= limit - PairNearest.Share * limit - Tolerance, $"limit {limit}: proved no nearer than {floor}");
        }
    }

    // Helicoids.Least, the least of a quadratic over the unit square: where the quadratic is convex but nearly flat along
    // one direction (two strips nearly parallel, as two flanks are), its least solved in floating point is ill-conditioned.
    // Its figure is no more than the exact least but for the rounding of Q's own evaluation, which Nearest takes off (a
    // few ulps of the coefficients' sizes: 1e-15 of their sum is allowed here, seven times the most a probe of 120,000
    // such quadratics found), and no more than 1e-11 of their sum below it (a fuzz of the method found 4.7e-12 at most:
    // the fifth case). The first two are from that probe: the solved
    // least just outside the square, the exact one just inside; the third, the review's, is above its exact least by its
    // evaluation's rounding; the fourth, the review's too, was 1.7e-7 below it, its certificate taken from the least
    // eigenvalue alone where Cramer's rule left a residual along the steep direction
    [Theory]
    [InlineData(1.9615786173902816, 6.241007944639107, -6.997779000555709, 4.315859430304969, -7.698246255092305, 2.3739352653352803)]
    [InlineData(1.7513197174103878, 5.1621398158276115, -6.013503883219887, 3.665676458038893, -6.293413879931485, 1.918151177921624)]
    [InlineData(0.7467878163418112, 0.004504676800005103, 1.1513632904082218, -5.555417575530892, -4.601975465155151, -0.6686725316088347)]
    [InlineData(9.37391114467919, 9.372675218361836, -18.74658614791344, 14.03600258240883, -14.035077464497853, 5.762140865253758)]
    [InlineData(8.436566132274892, 8.436567759158876, -16.87313389107328, 16.87404749259429, -16.874049119926887, 8.637622432553613)]
    public void A_nearly_flat_quadratic_s_least_over_the_square_is_its_exact_least_to_within_rounding_above_and_1e_11_below(double a, double b, double c, double d, double e, double k)
    {
        var (figure, _, _) = Helicoids.Least((a, b, c, d, e, k), 1, 1);
        Exact least = ExactLeast(a, b, c, d, e, k);
        double sizes = Math.Abs(a) + Math.Abs(b) + Math.Abs(c) + Math.Abs(d) + Math.Abs(e) + Math.Abs(k);
        double off = (Exact.Of(figure) - least).ToDouble();
        Assert.True(off <= 1e-15 * sizes, $"the figure {figure:R} is {off:R} above the exact least, more than Q's rounding");
        Assert.True(off >= -1e-11 * sizes, $"the figure {figure:R} is {-off:R} below the exact least");
    }

    // The least of the quadratic over the unit square in exact arithmetic: at the corners, on each edge where its quadratic in
    // one has its least inside it, and inside where it is convex and its least is there
    private static Exact ExactLeast(double a0, double b0, double c0, double d0, double e0, double k0)
    {
        Exact a = Exact.Of(a0), b = Exact.Of(b0), c = Exact.Of(c0), d = Exact.Of(d0), e = Exact.Of(e0), k = Exact.Of(k0);
        Exact zero = Exact.Of(0), one = Exact.Of(1), two = Exact.Of(2), four = Exact.Of(4);
        Exact Q(Exact s, Exact t) => a * s * s + b * t * t + c * s * t + d * s + e * t + k;
        bool Within(Exact x) => x.CompareTo(zero) >= 0 && x.CompareTo(one) <= 0;
        var candidates = new List<Exact> { Q(zero, zero), Q(one, zero), Q(zero, one), Q(one, one) };
        foreach (Exact s in new[] { zero, one })
        {
            if (b.CompareTo(zero) > 0 && -(c * s + e) / (two * b) is var t && Within(t))
            {
                candidates.Add(Q(s, t));
            }
        }

        foreach (Exact t in new[] { zero, one })
        {
            if (a.CompareTo(zero) > 0 && -(c * t + d) / (two * a) is var s && Within(s))
            {
                candidates.Add(Q(s, t));
            }
        }

        Exact det = four * a * b - c * c;
        if (det.CompareTo(zero) > 0)
        {
            Exact s = (c * e - two * b * d) / det, t = (c * d - two * a * e) / det;
            if (Within(s) && Within(t))
            {
                candidates.Add(Q(s, t));
            }
        }

        return candidates.Aggregate((x, y) => x.CompareTo(y) <= 0 ? x : y);
    }

    // A rational number, exact: a double is one, its mantissa over a power of two
    private readonly record struct Exact(System.Numerics.BigInteger N, System.Numerics.BigInteger D) : IComparable<Exact>
    {
        public static Exact Of(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            int exponent = (int)((bits >> 52) & 0x7FF);
            long mantissa = bits & 0xFFFFFFFFFFFFFL;
            if (exponent == 0)
            {
                exponent = 1;
            }
            else
            {
                mantissa |= 1L << 52;
            }

            System.Numerics.BigInteger n = bits < 0 ? -mantissa : mantissa;
            int shift = exponent - 1075;
            return shift >= 0 ? new Exact(n << shift, 1) : Make(n, System.Numerics.BigInteger.One << -shift);
        }

        private static Exact Make(System.Numerics.BigInteger n, System.Numerics.BigInteger d)
        {
            if (d.Sign < 0)
            {
                (n, d) = (-n, -d);
            }

            var g = System.Numerics.BigInteger.GreatestCommonDivisor(n, d);
            return g.IsOne || g.IsZero ? new Exact(n, d) : new Exact(n / g, d / g);
        }

        public static Exact operator +(Exact x, Exact y) => Make(x.N * y.D + y.N * x.D, x.D * y.D);
        public static Exact operator -(Exact x, Exact y) => Make(x.N * y.D - y.N * x.D, x.D * y.D);
        public static Exact operator -(Exact x) => new(-x.N, x.D);
        public static Exact operator *(Exact x, Exact y) => Make(x.N * y.N, x.D * y.D);
        public static Exact operator /(Exact x, Exact y) => Make(x.N * y.D, x.D * y.N);
        public int CompareTo(Exact other) => (N * other.D).CompareTo(other.N * D);
        public double ToDouble() => (double)(N * System.Numerics.BigInteger.Pow(10, 40) / D) / 1e40;
    }
}
