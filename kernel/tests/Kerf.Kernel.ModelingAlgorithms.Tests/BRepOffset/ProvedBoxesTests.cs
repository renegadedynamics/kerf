// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The size check's enclosure (<c>ProvedBoxes</c>, decision 2826): it holds every point of the shape, comes within its
/// limit where the shape does, and costs little on dense faces, right or wrong.
/// </summary>
public class ProvedBoxesTests(ITestOutputHelper output)
{
    private static readonly Point3D Origin = new(0, 0, 0);

    // The tea cup's bowl shelled 3 inwards, open at both ends (as OffsetSizeTests builds it)
    private static (Solid Bowl, Shape Shell) TeaCup()
    {
        double chord = Math.Sqrt(39 * 39 + 95 * 95), third = chord / 3, m0 = 1.75 / Math.Sqrt(1.25), m1 = 1 / Math.Sqrt(1.49);
        Point3D[] poles = [new(30, 0, 10), new(30 + third * m0, 0, 10 + third * 0.5 * m0), new(69 - third * 0.7 * m1, 0, 105 - third * m1), new(69, 0, 105)];
        Edge[] edges =
        [
            Edge.FromCurve(new BSplineCurve3D(poles, [0, chord], [4, 4], 3)).Value,
            Edge.Line(new Point3D(69, 0, 105), new Point3D(0, 0, 105)).Value,
            Edge.Line(new Point3D(0, 0, 105), Origin).Value,
            Edge.Line(Origin, new Point3D(40, 0, 0)).Value,
            Edge.Line(new Point3D(40, 0, 0), new Point3D(30, 0, 10)).Value,
        ];
        Solid bowl = Face.FromWire(Wire.FromEdges(edges).Value).Value.Revolve(Axis3D.ZAxis).Value.Shape.AllSolids()[0];
        Face[] planes = [.. bowl.AllFaces().Where(f => f.TryGetSurface(out Surface? s) && s is PlaneSurface)];
        return (bowl, bowl.ThickSolid(planes, -3).Value.Shape);
    }

    // The shell's box is exactly ±69 across and 0 to 105 along Z: the enclosure holds it, and within the size check's own
    // limit (1% of the diagonal and the thickness past it) comes inside that, though the inner wall's loose box reaches to
    // −170. The inner wall is an offset surface, bounded by its basis (the outer wall) grown by 3 every way, so its bound
    // reaches 3 past the shell across and above; below, where planes bound it, it is the shell's own
    [Fact]
    public void The_enclosure_of_the_tea_cups_shell_holds_it_and_comes_within_its_limit()
    {
        var (_, shell) = TeaCup();
        var exact = new BoundingBox(new Point3D(-69, -69, 0), new Point3D(69, 69, 105));
        var limit = exact.Enlarged(0.01 * exact.Minimum.DistanceTo(exact.Maximum) + 3);
        Assert.False(ProvedBoxes.Within(shell.Bounds(optimal: false).Value, limit));
        BoundingBox box = ProvedBoxes.Enclosing(shell, limit);
        output.WriteLine($"enclosure {box.Minimum} .. {box.Maximum}");
        var inside = new BoundingBox(new Point3D(-69 + 1e-6, -69 + 1e-6, 1e-6), new Point3D(69 - 1e-6, 69 - 1e-6, 105 - 1e-6));
        Assert.True(ProvedBoxes.Within(inside, box), $"the enclosure {box.Minimum} .. {box.Maximum} misses part of the shell");
        Assert.True(ProvedBoxes.Within(box, limit));
        Assert.InRange(box.Minimum.Z, -1e-5, 0);
        // A limit inside the shell's own box can't be met by anything that holds it
        var smaller = new BoundingBox(new Point3D(-68.5, -68.5, 0.5), new Point3D(68.5, 68.5, 104.5));
        Assert.False(ProvedBoxes.Within(ProvedBoxes.Enclosing(shell, smaller), smaller));
    }

    // Face by face, with the refusal on sampled points first and without it, the enclosure holds the points the face's tight
    // box found (sampled points of it, a hair grown): the tea cup's shell (its inner wall an offset surface, its rims planes
    // bounded by fitted circles, its outer wall turned), the dense wave's prism (its top and foot B-spline faces), periodic
    // faces covering their whole period, a single patch, and periodic faces across their seam (K-40)
    [Fact]
    public void Each_faces_enclosure_holds_its_points()
    {
        var (_, shell) = TeaCup();
        Shape[] shapes = [shell, Wave(12), Periodic(3, 2), Periodic(3, 1), Periodic(5, 2), OnePatch(), AcrossSeam(false), AcrossSeam(true)];
        foreach (var (sampledFirst, k, face) in from first in new[] { true, false }
                                                 from k in Enumerable.Range(0, shapes.Length)
                                                 from face in shapes[k].AllFaces()
                                                 select (first, k, face))
        {
            {
                BoundingBox sampled = face.Bounds(optimal: true).Value;
                var size = sampled.Minimum.DistanceTo(sampled.Maximum);
                // Room for an offset face's bound, its basis's grown by 3 every way, so none stops past the limit
                var limit = sampled.Enlarged(0.05 * size + 6);
                BoundingBox box = ProvedBoxes.Enclosing(face, limit, sampledFirst);
                double hair = 1e-6 * Math.Max(1, size);
                // Drawn in by a hair where it has room (a planar face's box is flat one way)
                static (double, double) In(double lo, double hi, double by) => hi - lo > 2 * by ? (lo + by, hi - by) : ((lo + hi) / 2, (lo + hi) / 2);
                var (x0, x1) = In(sampled.Minimum.X, sampled.Maximum.X, hair);
                var (y0, y1) = In(sampled.Minimum.Y, sampled.Maximum.Y, hair);
                var (z0, z1) = In(sampled.Minimum.Z, sampled.Maximum.Z, hair);
                var points = BoundingBox.Of(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1));
                face.TryGetSurface(out Surface? surface);
                Assert.True(ProvedBoxes.Within(points, box), $"a {surface?.GetType().Name} face's enclosure {box.Minimum} .. {box.Maximum} misses its points {sampled.Minimum} .. {sampled.Maximum}");
                // The shell and the wave come within it; the rest are held to holding their points (the theory above)
                Assert.True(k > 1 || ProvedBoxes.Within(box, limit));
            }
        }
    }

    // A face on a B-spline surface periodic in U, covering its whole period: 8 spans each knot of multiplicity m, degree d in U
    // and 1 in V, its 8m poles round Z at radii from 2 to 13 (a fixed scatter), at z = 0 and 1. Before the review of e7bf4b290
    // such a direction, kept whole, had its patches read from the wrong poles: at d = 3, m = 2 the "enclosure" was a sliver
    // by (10, 0, 0) of a face spanning −7.9 to 8.4
    private static Face Periodic(int degree, int multiplicity)
    {
        int count = 8 * multiplicity;
        var rng = new Random(degree * 10 + multiplicity);
        var points = new Point3D[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble();
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
        }
        double[] uKnots = [.. Enumerable.Range(0, 9).Select(k => (double)k)];
        int[] uMults = [.. Enumerable.Repeat(multiplicity, 9)];
        var surface = new BSplineSurface(new Grid<Point3D>(points, count, 2), uKnots, [0, 1], uMults, [2, 2], degree, 1, uPeriodic: true);
        return Face.FromSurface(surface).Value;
    }

    // K-40: a face from u = −0.5 to 0.5 on a surface periodic in U over [0, 8], kept as [7.5, 8.5]: 8 spans of degree 3, each knot
    // of multiplicity 2, uneven, rational (weights 0.3 to 4) or not, degree 1 in V, its poles round Z at radii 2 to 13, at z = 0
    // and 1. Its range crosses the seam: the refinement took none of it and kept the loose box, which was sampled and fell
    // short of the face
    private static Face AcrossSeam(bool rational)
    {
        const int count = 16;
        var rng = new Random(rational ? 7 : 8);
        var points = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble();
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = rational ? 0.3 + 3.7 * rng.NextDouble() : 1;
        }
        var lengths = Enumerable.Range(0, 8).Select(_ => 0.3 + rng.NextDouble()).ToArray();
        var knots = new double[9];
        for (int k = 1; k <= 8; k++)
        {
            knots[k] = k == 8 ? 8 : knots[k - 1] + 8 * lengths[k - 1] / lengths.Sum();
        }
        var surface = new BSplineSurface(new Grid<Point3D>(points, count, 2), knots, [0, 1], [.. Enumerable.Repeat(2, 9)], [2, 2], 3, 1,
                                         uPeriodic: true, weights: rational ? new Grid<double>(weights, count, 2) : default);
        return Face.FromSurface(surface, (new Interval(-0.5, 0.5), new Interval(0, 1))).Value;
    }

    // The face across the seam is refined, from the two parts of its range either side of the seam, the refusal on sampled
    // points first or not: its enclosure holds its points and comes within a limit a hundredth of its size past them, which
    // its loose box (its poles' hull) reaches past
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void A_face_across_its_seam_is_refined(bool rational, bool sampledFirst)
    {
        Face face = AcrossSeam(rational);
        Assert.True(face.UVBounds().Value.U.Maximum > 8, $"the face's range {face.UVBounds().Value.U} doesn't cross the seam");
        BoundingBox sampled = face.Bounds(optimal: true).Value;
        double size = sampled.Minimum.DistanceTo(sampled.Maximum);
        BoundingBox limit = sampled.Enlarged(0.01 * size);
        Assert.False(ProvedBoxes.Within(face.Bounds(optimal: false).Value, limit));
        BoundingBox box = ProvedBoxes.Enclosing(face, limit, sampledFirst);
        output.WriteLine($"rational {rational}: {ProvedBoxes.s_lastPieces} pieces, enclosure {box.Minimum} .. {box.Maximum}, points {sampled.Minimum} .. {sampled.Maximum}");
        Assert.True(ProvedBoxes.s_lastPieces > 0);
        Assert.True(ProvedBoxes.Within(Drawn(sampled, 1e-6 * Math.Max(1, size)), box),
                    $"the enclosure {box.Minimum} .. {box.Maximum} misses the face's points {sampled.Minimum} .. {sampled.Maximum}");
        Assert.True(ProvedBoxes.Within(box, limit), $"the enclosure {box.Minimum} .. {box.Maximum} reaches past {limit.Minimum} .. {limit.Maximum}");
    }

    // One bicubic patch, its last pole (the corner at u = v = 1, a point of the surface, at 5) its highest point, its four
    // inner poles at 8 lifting its loose box past it: refined, a hull that lost a pole would miss part of it
    private static Face OnePatch()
    {
        var points = new Point3D[16];
        for (int i = 0; i < 4; i++)
        {
            for (int j = 0; j < 4; j++)
            {
                points[i * 4 + j] = new Point3D(i, j, i == 3 && j == 3 ? 5 : i is 1 or 2 && j is 1 or 2 ? 8 : 0);
            }
        }
        var surface = new BSplineSurface(new Grid<Point3D>(points, 4, 4), [0, 1], [0, 1], [4, 4], [4, 4], 3, 3);
        return Face.FromSurface(surface).Value;
    }

    // The refinement alone (no refusal on sampled points first) holds each face's points, at a limit a hundredth past them
    // where it can't get within (then its bound reaches past and the result is refused) and at the size check's own, and says
    // how many pieces it took
    [Theory]
    [InlineData(3, 2)]
    [InlineData(3, 1)]
    [InlineData(5, 2)]
    [InlineData(3, 3)]
    [InlineData(0, 0)]
    public void The_refinement_alone_holds_periodic_and_single_patch_faces(int degree, int multiplicity)
    {
        Face face = degree == 0 ? OnePatch() : Periodic(degree, multiplicity);
        BoundingBox sampled = face.Bounds(optimal: true).Value;
        double size = sampled.Minimum.DistanceTo(sampled.Maximum);
        foreach (double past in new[] { 0.01, 0.01 * size + 1 })
        {
            BoundingBox limit = sampled.Enlarged(past);
            BoundingBox box = ProvedBoxes.Enclosing(face, limit, sampledFirst: false);
            bool within = ProvedBoxes.Within(box, limit);
            output.WriteLine($"degree {degree}, multiplicity {multiplicity}, limit {past:G4} past: {(within ? "within" : "past")}, "
                             + $"{ProvedBoxes.s_lastPieces} pieces, enclosure {box.Minimum} .. {box.Maximum}, points {sampled.Minimum} .. {sampled.Maximum}");
            Assert.True(ProvedBoxes.Within(Drawn(sampled, 1e-6 * Math.Max(1, size)), box),
                        $"the enclosure {box.Minimum} .. {box.Maximum} misses the face's points {sampled.Minimum} .. {sampled.Maximum}");
        }
    }

    // A box drawn in by a hair where it has room (a planar face's box is flat one way)
    private static BoundingBox Drawn(BoundingBox box, double hair)
    {
        static (double, double) In(double lo, double hi, double by) => hi - lo > 2 * by ? (lo + by, hi - by) : ((lo + hi) / 2, (lo + hi) / 2);
        var (x0, x1) = In(box.Minimum.X, box.Maximum.X, hair);
        var (y0, y1) = In(box.Minimum.Y, box.Maximum.Y, hair);
        var (z0, z1) = In(box.Minimum.Z, box.Maximum.Z, hair);
        return BoundingBox.Of(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1));
    }

    // A periodic curve's range past its period, [0.8, 1.3] of [0, 1], is taken whole: the segments' hulls hold every point
    // of it, those past 1 among them (the range clamped to [0.8, 1] missed them)
    [Fact]
    public void A_periodic_curves_range_past_its_period_is_bounded_whole()
    {
        Point3D[] poles = [new(10, 0, 0), new(0, 10, 0), new(-10, 0, 0), new(0, -10, 0)];
        var curve = new BSplineCurve3D(poles, [0, 0.25, 0.5, 0.75, 1], [1, 1, 1, 1, 1], 3, periodic: true);
        var segments = ProvedBoxes.Segments(curve, 0.8, 1.3);
        Assert.NotNull(segments);
        var box = segments.Aggregate(BoundingBox.Empty, (b, s) => b.Union(ProvedBoxes.PolygonBox(s)));
        for (int i = 0; i <= 50; i++)
        {
            Point3D p = curve.Evaluate(0.8 + 0.5 * i / 50);
            Assert.True(ProvedBoxes.Within(new BoundingBox(p, p), box.Enlarged(1e-9)), $"{p} at {0.8 + 0.5 * i / 50} is outside {box.Minimum} .. {box.Maximum}");
        }
    }

    // A prism on a bicubic B-spline face of n × n spans over 10 × 10: a wave of amplitude 5, n / 2 half-waves each way, level
    // along the face's edges, so its sides are lines' extrusions; its poles reach a quarter or so past its points
    private static Shape Wave(int n)
    {
        int count = n + 3;
        var points = new Point3D[count * count];
        for (int i = 0; i < count; i++)
        {
            for (int j = 0; j < count; j++)
            {
                double x = 10.0 * i / (count - 1), y = 10.0 * j / (count - 1);
                bool edge = i == 0 || j == 0 || i == count - 1 || j == count - 1;
                points[i * count + j] = new Point3D(x, y, edge ? 0 : 5 * Math.Sin(n / 2 * Math.PI * x / 10) * Math.Sin(n / 2 * Math.PI * y / 10));
            }
        }
        var knots = Enumerable.Range(0, n + 1).Select(k => (double)k).ToArray();
        var mults = Enumerable.Range(0, n + 1).Select(k => k == 0 || k == n ? 4 : 1).ToArray();
        var surface = new BSplineSurface(new Grid<Point3D>(points, count, count), knots, knots, mults, mults, 3, 3);
        Face face = Face.FromSurface(surface).Value;
        return face.Extrude(new Vector3D(0, 0, 20)).Value.Shape;
    }

    // The size check's box rule alone, with the reach an offset inwards by the distance has (the distance itself): the dense
    // prism is no offset of the box, only a shape whose loose box the rule must refine, so the offset's rules of volume
    // (decisions 1918 and 95801: a prism taking 488 from the box is no offset by 0.001) aren't what is timed here
    private (Diagnostic? Wrong, double Seconds, long Bytes) Timed(Shape input, double distance, Shape result)
    {
        long before = GC.GetTotalAllocatedBytes(precise: true);
        var clock = Stopwatch.StartNew();
        Diagnostic? wrong = OffsetVolumes.ThickeningReaches(input, Math.Abs(distance), result, "probe");
        clock.Stop();
        return (wrong, clock.Elapsed.TotalSeconds, GC.GetTotalAllocatedBytes(precise: true) - before);
    }

    // Wrong: the dense prism against a box 100 away is refused at once, its faces' own points past the limit
    [Theory]
    [InlineData(10)]
    [InlineData(30)]
    public void A_dense_wrong_result_is_refused_quickly(int spans)
    {
        Shape prism = Wave(spans);
        Shape input = Solid.Box(12, 12, 32).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(100, -1, -6))));
        var (wrong, seconds, bytes) = Timed(input, -1, prism);
        output.WriteLine($"{spans} × {spans} spans, wrong: {seconds:F3} s, {bytes / 1e6:F1} MB, {wrong?.Message}");
        Assert.NotNull(wrong);
        Assert.Contains("reaches past its input's box", wrong.Message, StringComparison.Ordinal);
        Assert.True(seconds < 3, $"refusing took {seconds:F2} s");
    }

    // Right: the dense prism against a box of its own sampled extent, shelled a thousandth in, whose loose box (its poles)
    // reaches past that by more than the allowance: refined patch by patch, it passes
    [Theory]
    [InlineData(10)]
    [InlineData(30)]
    public void A_dense_right_result_passes_quickly(int spans)
    {
        Shape prism = Wave(spans);
        BoundingBox extent = prism.Bounds(optimal: true).Value;
        var size = extent.Maximum - extent.Minimum;
        Shape input = Solid.Box(size.X, size.Y, size.Z).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(extent.Minimum - Origin)));
        Assert.False(ProvedBoxes.Within(prism.Bounds(optimal: false).Value, input.Bounds(optimal: true).Value.Enlarged(0.01 * extent.Minimum.DistanceTo(extent.Maximum) + 1e-3)));
        var (wrong, seconds, bytes) = Timed(input, -1e-3, prism);
        output.WriteLine($"{spans} × {spans} spans, right: {seconds:F3} s, {bytes / 1e6:F1} MB, {wrong?.Message ?? "passed"}");
        Assert.Null(wrong);
        Assert.True(seconds < 3, $"passing took {seconds:F2} s");
    }

    // A tilted torus's face, whole and in part (decision 2950): its loose box, which the enclosure takes as proved, was
    // OCCT's, short of the torus (the tube's cross-section at eight points on it), so a limit 0.1 inside the face's
    // greatest x was met by the review's torus (radii 10 and 3, tilted π/8, turned 22°: the box reached 12.0534 where the
    // torus reaches 12.2388), and the size check passed a result reaching past its limit. The enclosure must now reach
    // past any limit the face does
    [Theory]
    [InlineData(0, 2 * Math.PI, 0, 2 * Math.PI)]
    [InlineData(0.3, 1.9, -0.6, 0.9)]
    [InlineData(4.0, 5.5, 1.0, 2.5)]
    public void A_tilted_torus_face_reaching_past_its_limit_is_never_within_it(double u1, double u2, double v1, double v2)
    {
        ToroidalSurface torus = FaceBoundaryBoxTests.TiltedTorus();
        Face face = Face.FromSurface(torus, (new Interval(u1, u2), new Interval(v1, v2))).Value;
        // The face's points: the sampler refines past its rectangle, so its points are kept to it
        BoundingBox reach = BoundingBox.Of([.. FaceBoundaryBoxTests.Sampled(torus, u1, u2, v1, v2, q => q.X >= u1 && q.X <= u2 && q.Y >= v1 && q.Y <= v2)]);
        double[] lows = [reach.Minimum.X, reach.Minimum.Y, reach.Minimum.Z], highs = [reach.Maximum.X, reach.Maximum.Y, reach.Maximum.Z];
        for (int side = 0; side < 6; side++)
        {
            // The face's own box, one side moved 0.1 inside it, the rest grown well clear
            double[] lo = [.. lows.Select(x => x - 100)], hi = [.. highs.Select(x => x + 100)];
            if (side < 3)
            {
                lo[side] = lows[side] + 0.1;
            }
            else
            {
                hi[side - 3] = highs[side - 3] - 0.1;
            }
            var limit = new BoundingBox(new Point3D(lo[0], lo[1], lo[2]), new Point3D(hi[0], hi[1], hi[2]));
            foreach (bool sampledFirst in new[] { true, false })
            {
                BoundingBox box = ProvedBoxes.Enclosing(face, limit, sampledFirst);
                output.WriteLine($"[{u1}, {u2}] × [{v1}, {v2}] side {side} sampled first {sampledFirst}: {box.Minimum} .. {box.Maximum}");
                Assert.False(ProvedBoxes.Within(box, limit), $"side {side}: the enclosure {box.Minimum} .. {box.Maximum} passed a limit the face reaches past");
            }
        }
    }
}
