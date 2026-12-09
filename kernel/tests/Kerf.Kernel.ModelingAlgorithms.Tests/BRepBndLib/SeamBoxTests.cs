// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// K-40: a box holds what it bounds. A face on a periodic B-spline across its seam was bounded by a grid of samples (its
/// range lies past the surface's stored period), which a rational or uneven surface bulges past between samples. The sweep
/// tries every kind of spline range against a dense sample of what it bounds.
/// </summary>
public class SeamBoxTests(ITestOutputHelper output)
{
    // The reviewer's probe: periodic in U, 8 spans of degree 3, each knot of multiplicity 2, rational (weights 0.3 to 4) and
    // non-uniform; degree 1 in V, its poles round Z at radii 2 to 13, at z = 0 and 1
    private static BSplineSurface Probe(int seed)
    {
        const int degree = 3, multiplicity = 2, spans = 8;
        int count = spans * multiplicity;
        var rng = new Random(seed);
        var points = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble(), w = 0.3 + 3.7 * rng.NextDouble();
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = w;
        }
        return new BSplineSurface(new Grid<Point3D>(points, count, 2), Knots(rng, uniform: false), [0, 1], [.. Enumerable.Repeat(multiplicity, spans + 1)],
                                  [2, 2], degree, 1, uPeriodic: true, weights: new Grid<double>(weights, count, 2));
    }

    // A face from u = −0.5 to 0.5, kept as [7.5, 8.5]: its box was a grid of samples, 0.015 short of the face in y
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    public void A_rational_periodic_face_across_its_seam_is_held_by_its_box(int seed)
    {
        BSplineSurface surface = Probe(seed);
        Face face = Face.FromSurface(surface, (new Interval(-0.5, 0.5), new Interval(0, 1))).Value;
        var (u, v) = face.UVBounds().Value;
        BoundingBox points = FacePoints(surface, u, v, 2000, 2);
        foreach (bool optimal in new[] { false, true })
        {
            BoundingBox box = face.Bounds(optimal).Value;
            output.WriteLine($"uv {u} {v}, optimal {optimal}: box {box.Minimum} .. {box.Maximum}; points {points.Minimum} .. {points.Maximum}");
            Assert.True(Short(box, points, 0) <= 0, $"box {box.Minimum} .. {box.Maximum} misses points {points.Minimum} .. {points.Maximum}");
        }
    }

    // A periodic range far enough out that moving it by whole periods would round by more than the parametric tolerance is
    // bounded by every pole (their hull holds the whole surface), neither wrapped nor refused; one a few million periods out
    // is still bounded by its own poles
    [Fact]
    public void A_range_too_many_periods_out_is_bounded_by_every_pole()
    {
        BSplineSurface surface = Probe(1);
        var bounds = new SurfaceBounds(surface);
        Box near = bounds.Box(8e5 + 7.5, 8e5 + 8.5, 0, 1, 0);
        Box here = bounds.Box(7.5, 8.5, 0, 1, 0);
        Assert.Equal(here.CornerMin().X, near.CornerMin().X, 12);
        Assert.Equal(here.CornerMax().Y, near.CornerMax().Y, 12);
        Box far = bounds.Box(8e9 + 7.5, 8e9 + 8.5, 0, 1, 0);
        Box all = bounds.Box(0, 8, 0, 1, 0);
        Assert.Equal(all.CornerMin(), far.CornerMin());
        Assert.Equal(all.CornerMax(), far.CornerMax());
    }

    // The review of 17b0ff8bb: a periodic cubic whose knots are stored far from 0 (at 1e7 or 1e9 to 8 more), and a face inside
    // that stored period, from 1 to 3 into it. Its range needs no moving, so it is read in the period as OCCT reads it; the
    // refusal of round 2 fired on it, and the loose box, the oriented box and both distances threw
    [Theory]
    [InlineData(1e7)]
    [InlineData(1e9)]
    public void A_face_on_knots_stored_far_from_zero_is_bounded_and_measured(double origin)
    {
        var rng = new Random(11);
        const int count = 16;
        var poles = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble(), w = 0.3 + 3.7 * rng.NextDouble();
            poles[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            poles[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = w;
        }
        double[] knots = [.. Enumerable.Range(0, 9).Select(k => origin + k)];
        var surface = new BSplineSurface(new Grid<Point3D>(poles, count, 2), knots, [0, 1], [.. Enumerable.Repeat(2, 9)], [2, 2], 3, 1,
                                         uPeriodic: true, weights: new Grid<double>(weights, count, 2));
        Face face = Face.FromSurface(surface, (new Interval(origin + 1, origin + 3), new Interval(0, 1))).Value;
        var (u, v) = face.UVBounds().Value;
        var points = new List<Point3D>();
        for (int i = 0; i <= 400; i++)
        {
            for (int j = 0; j <= 4; j++)
            {
                points.Add(surface.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / 400, v.Minimum + (v.Maximum - v.Minimum) * j / 4));
            }
        }
        BoundingBox sampled = BoundingBox.Of([.. points]);
        double size = sampled.Minimum.DistanceTo(sampled.Maximum);

        BoundingBox loose = face.Bounds(optimal: false).Value;
        Assert.True(Short(loose, sampled, 1e-10 * size) <= 0, $"the loose box {loose.Minimum} .. {loose.Maximum} misses {sampled.Minimum} .. {sampled.Maximum}");

        OrientedBox oriented = face.OrientedBounds().Value;
        Assert.False(oriented.IsEmpty);
        foreach (Point3D p in points)
        {
            Vector3D d = p - oriented.Center;
            Assert.True(Math.Abs(d.Dot(new Vector3D(oriented.XDirection.X, oriented.XDirection.Y, oriented.XDirection.Z))) <= oriented.HalfSize.X + 1e-6 * size
                        && Math.Abs(d.Dot(new Vector3D(oriented.YDirection.X, oriented.YDirection.Y, oriented.YDirection.Z))) <= oriented.HalfSize.Y + 1e-6 * size
                        && Math.Abs(d.Dot(new Vector3D(oriented.ZDirection.X, oriented.ZDirection.Y, oriented.ZDirection.Z))) <= oriented.HalfSize.Z + 1e-6 * size,
                        $"{p} lies outside the oriented box");
        }

        // A vertex and a solid off to one side: each distance within the sampling's reach of the nearest sampled point's
        var at = new Point3D(30, 1, 0.5);
        double toVertex = face.Distance(Vertex.VertexAt(at)).Value.Value;
        double sampledToVertex = points.Min(p => p.DistanceTo(at));
        Assert.InRange(toVertex, sampledToVertex - 0.05, sampledToVertex + 1e-6);
        var block = new BoundingBox(new Point3D(30, -1, -0.5), new Point3D(32, 1, 1.5));
        Solid solid = Solid.Box(block.Minimum, block.Maximum).Value.Shape;
        double toSolid = face.Distance(solid).Value.Value;
        double sampledToSolid = points.Min(p => Math.Sqrt(Math.Pow(Math.Max(0, Math.Max(block.Minimum.X - p.X, p.X - block.Maximum.X)), 2)
                                                         + Math.Pow(Math.Max(0, Math.Max(block.Minimum.Y - p.Y, p.Y - block.Maximum.Y)), 2)
                                                         + Math.Pow(Math.Max(0, Math.Max(block.Minimum.Z - p.Z, p.Z - block.Maximum.Z)), 2)));
        Assert.InRange(toSolid, sampledToSolid - 0.05, sampledToSolid + 1e-6);
        output.WriteLine($"origin {origin}: loose {loose.Minimum} .. {loose.Maximum}; to the vertex {toVertex} (sampled {sampledToVertex}), to the solid {toSolid} (sampled {sampledToSolid})");
    }

    // A Bézier part reaching a hair (within the parametric tolerance) past [0, 1] is cut out as it is, its hull holding the
    // surface that hair further on, not clamped back to 1
    [Fact]
    public void A_bezier_part_a_hair_past_its_surface_is_extended()
    {
        var poles = new Point3D[] { new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0) };
        var bezier = new BezierSurface(new Grid<Point3D>(poles, 3, 2));
        double hair = 5e-10;
        Box box = new SurfaceBounds(bezier).Box(0.5, 1 + hair, 0, 1, 0);
        Assert.True(box.CornerMax().X >= bezier.Evaluate(1 + hair, 0).X, $"{box.CornerMax().X} < {bezier.Evaluate(1 + hair, 0).X}");
        Assert.Equal(1.0, box.CornerMin().X, 12);
    }

    // Decision 2850: an offset of a ruled surface isn't bounded by its edges. The offset by 0.3 of a periodic cubic surface
    // ruled across (degree 1 over one span in V), weights 0.01 to 100, over u from −0.6 to 0.6: bounded by its edges alone,
    // as its basis may be, its optimal box was 0.167 short in y. Its loose box holds it; its optimal box is now the surface's
    // over its parameters, which holds it. AdjustFaceBox cut it back to its edges, 0.167 short again (decision 2848's gap);
    // it now cuts a side only on proof that no interior critical point lies beyond the edges (decision 2977), so the box
    // holds the face
    [Fact]
    public void An_offset_of_a_ruled_surface_is_not_bounded_by_its_edges_alone()
    {
        var rng = new Random(9);
        var points = new Point3D[16];
        var weights = new double[16];
        for (int i = 0; i < 8; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                double a = 2 * Math.PI * i / 8, r = 2 + 11 * rng.NextDouble();
                points[i * 2 + j] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), j);
                weights[i * 2 + j] = 0.01 + (100 - 0.01) * rng.NextDouble();
            }
        }
        var ruled = new BSplineSurface(new Grid<Point3D>(points, 8, 2), [0, 0.4, 2, 2.1, 3.5, 5, 6.9, 7.2, 8], [0, 1], [.. Enumerable.Repeat(1, 9)], [2, 2],
                                       3, 1, uPeriodic: true, weights: new Grid<double>(weights, 8, 2));
        var offset = new OffsetSurface(ruled, 0.3);
        Face face = Face.FromSurface(offset, (new Interval(-0.6, 0.6), new Interval(0, 1))).Value;
        var (u, v) = face.UVBounds().Value;
        BoundingBox sampled = FacePoints(offset, u, v, 1200, 40);
        double slack = 1e-10 * Math.Max(1, sampled.Minimum.DistanceTo(sampled.Maximum));
        BoundingBox loose = face.Bounds(optimal: false).Value;
        Assert.True(Short(loose, sampled, slack) <= 0, $"the loose box {loose.Minimum} .. {loose.Maximum} misses points {sampled.Minimum} .. {sampled.Maximum}");
        var made = new Box();
        Kerf.Engine.Measurement.Bounds.AddOptimal(face, ref made, false, false, out int cuts);
        BoundingBox optimal = Bounding(made);
        Assert.Equal(face.Bounds(optimal: true).Value, optimal);
        bool cut = cuts > 0;
        Box whole = new SurfaceBounds(offset).BoxOptimal(u.Minimum, u.Maximum, v.Minimum, v.Maximum, 0);
        output.WriteLine($"optimal {optimal.Minimum} .. {optimal.Maximum} (cut by AdjustFaceBox: {cut}); surface's {whole.CornerMin()} .. {whole.CornerMax()}; points {sampled.Minimum} .. {sampled.Maximum}");
        Assert.True(Short(new BoundingBox(whole.CornerMin(), whole.CornerMax()), sampled, slack) <= 0, "the surface's own optimal box misses the face");
        Assert.True(Short(optimal, sampled, slack) <= 0,
                    $"the optimal box {optimal.Minimum} .. {optimal.Maximum} misses points {sampled.Minimum} .. {sampled.Maximum} (cut by AdjustFaceBox: {cut})");
    }

    // The sweep: every box of every face and edge below holds a dense sample of it (to rounding). Splines periodic in U, in V
    // or both, of degree 2, 3 and 5, each knot of every multiplicity from 1 to the degree, rational or not, knots even or
    // not, over a range inside the period, across the seam, the whole period and a whole period across the seam; the same
    // surfaces through an offset and a trimmed surface, and offsets of ruled ones (degree 1 across); Bézier surfaces and
    // curves whole and in part; periodic curves alike. Each face's loose box (BRepBndLib::Add) and optimal box (AddOptimal,
    // AddCurvedFaceOptimal), each edge's, and the geometric bounds of the raw range and the raw range a period on. All the
    // cases take about a minute, so by default every fourth is run (the same ones on every machine); KERF_BOX_SWEEP=1 runs
    // them all. Rational weights run from 0.01 to 100, their logarithms even. Before K-40's fixes (at weights 0.3 to 4) 1400 of
    // the 4880 boxes fell short: 1256 loose ones, every one over a range past the stored period and every Bézier part's, by
    // up to 1.5, and 144 faces' optimal boxes, by up to 10.4. Now no loose, geometric or edge box falls short; two gaps of
    // the optimal boxes are pinned case by case (SeamBoxKnownGaps): faces' boxes cut back by AdjustFaceBox, told by the path
    // that made them (decision 2848's 118, closed by decision 2977 but for one whose boundary's search falls short), and
    // optimal searches short at extreme weights (decision 2851). Any other short box fails, and so does a gap closed or a
    // new case in it
    [Fact]
    public void Every_spline_box_holds_its_points()
    {
        int stride = Environment.GetEnvironmentVariable("KERF_BOX_SWEEP") == "1" ? 1 : 4, cases = 0;
        bool Take() => cases++ % stride == 0;
        var failures = new List<string>();
        int checks = 0;
        // Two known gaps of the optimal boxes, left to K-40b and pinned case by case (SeamBoxKnownGaps): a face's box cut back
        // by AdjustFaceBox (decision 2848), and the numerical search of a surface's or curve's own optimal box falling short
        // at extreme weights (decision 2851). Every other short box, loose, geometric, edge or optimal, is a failure
        // A gap's case is counted only where it is short by more than 1e-7 of its size: one shorter is at the level of rounding
        // (those seen were at most 6e-9 of their size; the least real gap is 4e-5), which differs by an ulp between machines
        // (Math.Pow, Sin, Cos), so it is tallied apart and reported, neither counted nor failed
        var cutGap = new List<(string Name, double Short)>();
        var searchGap = new List<(string Name, double Short)>();
        var rounding = new List<string>();
        void Gap(List<(string, double)> gap, string what, BoundingBox box, BoundingBox points, double size)
        {
            if (Short(box, points, 1e-7 * Math.Max(1, size)) > 0)
            {
                gap.Add((what, Short(box, points, 0)));
            }
            else
            {
                rounding.Add(what);
            }
        }
        void Check(string what, Box box, BoundingBox points)
        {
            checks++;
            double size = points.Minimum.DistanceTo(points.Maximum);
            var b = new BoundingBox(box.CornerMin(), box.CornerMax());
            double shortBy = Short(b, points, 1e-10 * Math.Max(1, size));
            if (shortBy > 0)
            {
                // A surface's, curve's or edge's optimal box is the search itself
                if (what.EndsWith("optimal box", StringComparison.Ordinal))
                {
                    Gap(searchGap, what, b, points, size);
                }
                else
                {
                    failures.Add(FormattableString.Invariant($"{what}: short by {shortBy:G3}"));
                }
            }
        }
        void CheckBox(string what, BoundingBox box, BoundingBox points)
            => Check(what, new Box(box.Minimum, box.Maximum), points);
        // A face's optimal box: the search's gap where the surface's own optimal box over the face's parameters falls short
        // too; AdjustFaceBox's where that holds the face and AdjustFaceBox cut this box (the path that made it, not its shape:
        // a box of the edges alone, decision 2850's mistake, looks the same); a failure otherwise
        void CheckOptimal(string what, Face face, Surface surface, BoundingBox points)
        {
            checks++;
            var made = new Box();
            Kerf.Engine.Measurement.Bounds.AddOptimal(face, ref made, false, false, out int cuts);
            BoundingBox box = Bounding(made);
            double size = points.Minimum.DistanceTo(points.Maximum), slack = 1e-10 * Math.Max(1, size);
            double shortBy = Short(box, points, slack);
            if (shortBy <= 0)
            {
                return;
            }
            var (u, v) = face.UVBounds().Value;
            Box whole = new SurfaceBounds(surface).BoxOptimal(u.Minimum, u.Maximum, v.Minimum, v.Maximum, 0);
            if (Short(new BoundingBox(whole.CornerMin(), whole.CornerMax()), points, slack) > 0)
            {
                Gap(searchGap, what, box, points, size);
            }
            else if (cuts > 0)
            {
                Gap(cutGap, what, box, points, size);
            }
            else
            {
                failures.Add(FormattableString.Invariant($"{what}: short by {shortBy:G3}"));
            }
        }

        (double, double)[] periodicRanges = [(1.3, 3.7), (-0.5, 0.5), (0, 8), (-3.3, 4.7)];
        string[] rangeNames = ["inside", "across", "whole", "whole across"];
        foreach (int degree in new[] { 2, 3, 5 })
        {
            for (int m = 1; m <= degree; m++)
            {
                foreach (bool rational in new[] { false, true })
                {
                    foreach (bool uniform in new[] { true, false })
                    {
                        int seed = degree * 1000 + m * 100 + (rational ? 10 : 0) + (uniform ? 1 : 0);
                        foreach (Periodicity periodic in Enum.GetValues<Periodicity>())
                        {
                            BSplineSurface surface = Spline(degree, m, rational, uniform, periodic, seed);
                            for (int r = 0; r < periodicRanges.Length; r++)
                            {
                                var (a, b) = periodicRanges[r];
                                var (u, v) = periodic switch
                                {
                                    Periodicity.U => (new Interval(a, b), new Interval(0.4, 2.6)),
                                    Periodicity.V => (new Interval(0.4, 2.6), new Interval(a, b)),
                                    _ => (new Interval(a, b), new Interval(a, b)),
                                };
                                string name = $"spline {periodic} d{degree} m{m}{(rational ? " rational" : "")}{(uniform ? "" : " uneven")} {rangeNames[r]}";
                                if (Take())
                                {
                                    SweepSurface(name, surface, u, v, Check, CheckBox, CheckOptimal);
                                }
                                if (periodic == Periodicity.U && m < degree && Take())
                                {
                                    var offset = new OffsetSurface(surface, rational ? -0.7 : 0.7);
                                    SweepSurface($"offset {name}", offset, u, v, Check, CheckBox, CheckOptimal);
                                }
                                if (periodic == Periodicity.U && m < degree && Take())
                                {
                                    // An offset of a ruled surface, which isn't ruled: not bounded by its edges
                                    var ruled = new OffsetSurface(Ruled(degree, m, rational, uniform, seed), rational ? 0.7 : -0.7);
                                    SweepSurface($"offset ruled {name}", ruled, u, new Interval(0, 1), Check, CheckBox, CheckOptimal);
                                }
                                if (periodic == Periodicity.U && Take())
                                {
                                    var trimmed = new TrimmedSurface(surface, a, b, 0.4, 2.6);
                                    SweepFace($"trimmed {name}", trimmed, Face.FromSurface(trimmed).Value, CheckBox, CheckOptimal);
                                }
                            }
                        }
                        BSplineCurve3D curve = PeriodicCurve(degree, m, rational, uniform, seed);
                        for (int r = 0; r < periodicRanges.Length; r++)
                        {
                            var (a, b) = periodicRanges[r];
                            if (Take())
                            {
                                SweepCurve($"curve d{degree} m{m}{(rational ? " rational" : "")}{(uniform ? "" : " uneven")} {rangeNames[r]}", curve, a, b, Check, CheckBox);
                            }
                        }
                    }
                }
            }
        }
        foreach (var (du, dv) in new[] { (2, 2), (3, 3), (5, 5), (3, 2), (5, 3) })
        {
            foreach (bool rational in new[] { false, true })
            {
                int seed = du * 10 + dv + (rational ? 500 : 0);
                BezierSurface bezier = Bezier(du, dv, rational, seed);
                foreach (var (u, v) in new[] { (new Interval(0, 1), new Interval(0, 1)), (new Interval(0.2, 0.7), new Interval(0.1, 0.9)), (new Interval(0.6, 1), new Interval(0, 0.35)) })
                {
                    if (Take())
                    {
                        SweepSurface($"bezier {du}x{dv}{(rational ? " rational" : "")} {u} {v}", bezier, u, v, Check, CheckBox, CheckOptimal);
                    }
                }
                BezierCurve3D bc = BezierCurve(du, rational, seed);
                foreach (var (a, b) in new[] { (0.0, 1.0), (0.2, 0.7), (0.65, 1.0) })
                {
                    if (Take())
                    {
                        SweepCurve($"bezier curve d{du}{(rational ? " rational" : "")} [{a}, {b}]", bc, a, b, Check, CheckBox);
                    }
                }
            }
        }
        output.WriteLine($"{checks} boxes checked of {cases} cases (every {stride}), {failures.Count} short; known gaps: "
                         + $"{cutGap.Count} faces' optimal boxes cut back by AdjustFaceBox, {searchGap.Count} optimal searches short");
        // Grouped by kind of box and of shape, the degree, multiplicity and Bézier ranges left out
        foreach (var group in failures.GroupBy(f => System.Text.RegularExpressions.Regex.Replace(f[..f.LastIndexOf(':')], @" d\d m\d| \[[^\]]*\]| \d+x\d+", "")).OrderBy(g => g.Key))
        {
            output.WriteLine($"{group.Count(),4} {group.Key}, at most {group.Max(f => double.Parse(f[(f.LastIndexOf(' ') + 1)..], System.Globalization.CultureInfo.InvariantCulture)):G3}");
        }
        foreach (string failure in failures.Take(60))
        {
            output.WriteLine(failure);
        }
        Assert.True(failures.Count == 0, $"{failures.Count} of {checks} boxes miss what they bound; the first: {string.Join("; ", failures.Take(5))}");
        output.WriteLine($"{rounding.Count} optimal boxes short at rounding's level, neither counted nor failed: {string.Join("; ", rounding)}");
        foreach (var (name, by) in cutGap)
        {
            output.WriteLine(FormattableString.Invariant($"cut gap: [\"{name}\"] = {by:R},"));
        }
        foreach (var (name, by) in searchGap)
        {
            output.WriteLine(FormattableString.Invariant($"search gap: [\"{name}\"] = {by:R},"));
        }
        // The known gaps, exactly: each case listed with a bound on its shortfall (a quarter more than its own), and as many as the
        // run takes of them. One closed, one more, or one falling further short fails, to be looked at (K-40b closes them;
        // then take them out of this test and of decisions 2848 and 2851)
        bool full = stride == 1;
        foreach (var (gap, known, kind) in new[] { (cutGap, SeamBoxKnownGaps.AdjustFaceBoxCuts, "a face's optimal box cut short by AdjustFaceBox"),
                                                   (searchGap, SeamBoxKnownGaps.OptimalSearches, "an optimal search short") })
        {
            foreach (var (name, by) in gap)
            {
                Assert.True(known.TryGetValue(name, out double bound), $"{kind}, not known: {name}, by {by:G3}");
                Assert.True(by <= bound, $"{kind} further than known: {name}, by {by:G3} where at most {bound:G3} is known");
            }
        }
        Assert.Equal(full ? SeamBoxKnownGaps.AdjustFaceBoxCuts.Count : SeamBoxKnownGaps.AdjustFaceBoxCutsSampled, cutGap.Count);
        Assert.Equal(full ? SeamBoxKnownGaps.OptimalSearches.Count : SeamBoxKnownGaps.OptimalSearchesSampled, searchGap.Count);
    }

    private enum Periodicity { U, V, Both }

    private void SweepSurface(string name, Surface surface, Interval u, Interval v, Action<string, Box, BoundingBox> check, Action<string, BoundingBox, BoundingBox> checkBox,
                              Action<string, Face, Surface, BoundingBox> checkOptimal)
    {
        // The geometric bounds over the raw range, and over it a period on where the surface is periodic
        BoundingBox raw = FacePoints(surface, u, v, 120, 120);
        var bounds = new SurfaceBounds(surface);
        check($"{name}: surface box", bounds.Box(u.Minimum, u.Maximum, v.Minimum, v.Maximum, 0), raw);
        check($"{name}: surface optimal box", bounds.BoxOptimal(u.Minimum, u.Maximum, v.Minimum, v.Maximum, 0), raw);
        if (surface.IsUPeriodic || surface.IsVPeriodic)
        {
            double du = surface.IsUPeriodic ? surface.UPeriod : 0, dv = surface.IsVPeriodic ? surface.VPeriod : 0;
            check($"{name}: surface box a period on", bounds.Box(u.Minimum + du, u.Maximum + du, v.Minimum + dv, v.Maximum + dv, 0), raw);
        }
        SweepFace(name, surface, Face.FromSurface(surface, (u, v)).Value, checkBox, checkOptimal);
    }

    private static void SweepFace(string name, Surface surface, Face face, Action<string, BoundingBox, BoundingBox> checkBox,
                                  Action<string, Face, Surface, BoundingBox> checkOptimal)
    {
        var (fu, fv) = face.UVBounds().Value;
        BoundingBox points = FacePoints(surface, fu, fv, 120, 120);
        checkBox($"{name}: face box", face.Bounds(optimal: false).Value, points);
        checkOptimal($"{name}: face optimal box", face, surface, points);
    }

    private static void SweepCurve(string name, Curve3D curve, double a, double b, Action<string, Box, BoundingBox> check, Action<string, BoundingBox, BoundingBox> checkBox)
    {
        BoundingBox points = CurvePoints(curve, a, b, 4000);
        var bounds = new CurveBounds(curve);
        check($"{name}: curve box", bounds.Box(a, b, 0), points);
        check($"{name}: curve optimal box", bounds.BoxOptimal(a, b, 0), points);
        if (curve.IsPeriodic)
        {
            check($"{name}: curve box a period on", bounds.Box(a + curve.Period, b + curve.Period, 0), points);
        }
        Edge edge = Edge.FromCurve(curve, new Interval(a, b)).Value;
        checkBox($"{name}: edge box", edge.Bounds(optimal: false).Value, points);
        checkBox($"{name}: edge optimal box", edge.Bounds(optimal: true).Value, points);
    }

    // A weight from 0.01 to 100, its logarithm even
    private static double Weight(Random rng) => Math.Pow(10, 4 * rng.NextDouble() - 2);

    // 8 spans over [0, 8], even or of random lengths
    private static double[] Knots(Random rng, bool uniform)
    {
        var lengths = Enumerable.Range(0, 8).Select(_ => uniform ? 1 : 0.3 + rng.NextDouble()).ToArray();
        double total = lengths.Sum();
        var knots = new double[9];
        for (int k = 1; k <= 8; k++)
        {
            knots[k] = knots[k - 1] + 8 * lengths[k - 1] / total;
        }
        knots[8] = 8;
        return knots;
    }

    // A periodic direction: 8 spans each knot of multiplicity m. A non-periodic one: degree 2, 3 spans over [0, 3]. Periodic
    // in one direction, the poles go round Z at radii 2 to 13 and climb with the other; in both, round a torus of radii 10
    // to 15 and 2 to 6. Weights 0.3 to 4 where rational
    private static BSplineSurface Spline(int degree, int m, bool rational, bool uniform, Periodicity periodic, int seed)
    {
        var rng = new Random(seed * 7 + (int)periodic);
        int around = 8 * m, along = 5;
        bool uP = periodic != Periodicity.V, vP = periodic != Periodicity.U;
        int nu = uP ? around : along, nv = vP ? around : along;
        var points = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                double r = 2 + 11 * rng.NextDouble();
                if (periodic == Periodicity.Both)
                {
                    double a = 2 * Math.PI * i / nu, c = 2 * Math.PI * j / nv, big = 10 + 5 * rng.NextDouble(), small = 2 + 4 * rng.NextDouble();
                    points[i * nv + j] = new Point3D((big + small * Math.Cos(c)) * Math.Cos(a), (big + small * Math.Cos(c)) * Math.Sin(a), small * Math.Sin(c));
                }
                else
                {
                    int k = uP ? i : j, h = uP ? j : i;
                    double a = 2 * Math.PI * k / around;
                    points[i * nv + j] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), h + rng.NextDouble() - 0.5);
                }
                weights[i * nv + j] = rational ? Weight(rng) : 1;
            }
        }
        double[] periodicKnots = Knots(rng, uniform);
        int[] periodicMults = [.. Enumerable.Repeat(m, 9)];
        double[] openKnots = [0, 1, 2, 3];
        int[] openMults = [3, 1, 1, 3];
        return new BSplineSurface(new Grid<Point3D>(points, nu, nv),
                                  uP ? periodicKnots : openKnots, vP ? periodicKnots : openKnots,
                                  uP ? periodicMults : openMults, vP ? periodicMults : openMults,
                                  uP ? degree : 2, vP ? degree : 2, uP, vP,
                                  rational ? new Grid<double>(weights, nu, nv) : default);
    }

    // Periodic in U as the probe is, of degree 1 in V over one span: its poles round Z at radii 2 to 13, at z = 0 and 1
    private static BSplineSurface Ruled(int degree, int m, bool rational, bool uniform, int seed)
    {
        var rng = new Random(seed * 11 + 3);
        int count = 8 * m;
        var points = new Point3D[count * 2];
        var weights = new double[count * 2];
        for (int i = 0; i < count; i++)
        {
            double angle = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble(), w = Weight(rng);
            points[i * 2] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 0);
            points[i * 2 + 1] = new Point3D(r * Math.Cos(angle), r * Math.Sin(angle), 1);
            weights[i * 2] = weights[i * 2 + 1] = rational ? w : 1;
        }
        return new BSplineSurface(new Grid<Point3D>(points, count, 2), Knots(rng, uniform), [0, 1], [.. Enumerable.Repeat(m, 9)], [2, 2],
                                  degree, 1, uPeriodic: true, weights: rational ? new Grid<double>(weights, count, 2) : default);
    }

    private static BSplineCurve3D PeriodicCurve(int degree, int m, bool rational, bool uniform, int seed)
    {
        var rng = new Random(seed * 13 + 5);
        int count = 8 * m;
        var poles = new Point3D[count];
        var weights = new double[count];
        for (int i = 0; i < count; i++)
        {
            double a = 2 * Math.PI * i / count, r = 2 + 11 * rng.NextDouble();
            poles[i] = new Point3D(r * Math.Cos(a), r * Math.Sin(a), 2 * rng.NextDouble() - 1);
            weights[i] = Weight(rng);
        }
        return new BSplineCurve3D(poles, Knots(rng, uniform), [.. Enumerable.Repeat(m, 9)], degree, periodic: true, rational ? weights : default);
    }

    private static BezierSurface Bezier(int du, int dv, bool rational, int seed)
    {
        var rng = new Random(seed);
        var points = new Point3D[(du + 1) * (dv + 1)];
        var weights = new double[points.Length];
        for (int i = 0; i <= du; i++)
        {
            for (int j = 0; j <= dv; j++)
            {
                points[i * (dv + 1) + j] = new Point3D(i * 3 + 4 * rng.NextDouble(), j * 3 + 4 * rng.NextDouble(), 10 * rng.NextDouble() - 5);
                weights[i * (dv + 1) + j] = Weight(rng);
            }
        }
        return new BezierSurface(new Grid<Point3D>(points, du + 1, dv + 1), rational ? new Grid<double>(weights, du + 1, dv + 1) : default);
    }

    private static BezierCurve3D BezierCurve(int degree, bool rational, int seed)
    {
        var rng = new Random(seed + 1);
        var poles = Enumerable.Range(0, degree + 1).Select(i => new Point3D(i * 3 + 4 * rng.NextDouble(), 10 * rng.NextDouble() - 5, 10 * rng.NextDouble() - 5)).ToArray();
        var weights = Enumerable.Range(0, degree + 1).Select(_ => Weight(rng)).ToArray();
        return new BezierCurve3D(poles, rational ? weights : default);
    }

    private static BoundingBox FacePoints(Surface surface, Interval u, Interval v, int nu, int nv)
    {
        var points = new Point3D[(nu + 1) * (nv + 1)];
        for (int i = 0; i <= nu; i++)
        {
            for (int j = 0; j <= nv; j++)
            {
                points[i * (nv + 1) + j] = surface.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / nu, v.Minimum + (v.Maximum - v.Minimum) * j / nv);
            }
        }
        return BoundingBox.Of(points);
    }

    private static BoundingBox CurvePoints(Curve3D curve, double a, double b, int n)
        => BoundingBox.Of([.. Enumerable.Range(0, n + 1).Select(i => curve.Evaluate(a + (b - a) * i / n))]);

    // A kernel box as the public BoundingBox reads it
    private static BoundingBox Bounding(in Box box)
    {
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return new BoundingBox(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1));
    }

    // How far the points reach past the box, less the slack; 0 or less where it holds them
    private static double Short(BoundingBox box, BoundingBox points, double slack)
        => new[]
        {
            box.Minimum.X - points.Minimum.X, box.Minimum.Y - points.Minimum.Y, box.Minimum.Z - points.Minimum.Z,
            points.Maximum.X - box.Maximum.X, points.Maximum.Y - box.Maximum.Y, points.Maximum.Z - box.Maximum.Z,
        }.Max() - slack;
}
