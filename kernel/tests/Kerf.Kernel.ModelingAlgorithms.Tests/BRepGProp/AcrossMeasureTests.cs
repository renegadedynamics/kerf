// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Measurement;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 89216: a long face whose long sides aren't exact isolines is integrated across, its inner integral along V, in work that
/// grows with its spans and not their square. The figures are held to an integration of this file's own: the region between
/// two graphs over U, less a hole, by 24 Gauss points on each piece between the knots.
/// </summary>
public class AcrossMeasureTests(ITestOutputHelper output)
{
    // One face in so many is measured, for time; all of them were for decisions 89216 and 89217
    private const int Every = 5;

    // Counted on this test's own thread
    private readonly bool _counting = MeasurementGauss.s_counting = true;

    private sealed record Long(string Name, Surface Surface, double[] Knots, BSplineCurve2D Low, BSplineCurve2D High, (double U, double V, double R)? Hole)
    {
        // The hole's edge on the face, a circle of many spans in place of the circle itself
        public BSplineCurve2D? Ring { get; init; }
    }

    // Knots of `spans` spans from 0 to 1, even, crowded to the start (k^2), or of uneven widths
    private static double[] Knots(int spans, string kind)
    {
        var random = new Random(spans);
        double[] widths = [.. Enumerable.Range(0, spans).Select(i => kind switch { "crowded" => (2 * i + 1.0), "uneven" => 0.05 + random.NextDouble(), _ => 1.0 })];
        double total = widths.Sum(), at = 0;
        var knots = new double[spans + 1];
        for (int i = 0; i < spans; i++)
        {
            at += widths[i];
            knots[i + 1] = i == spans - 1 ? 1 : at / total;
        }
        return knots;
    }

    private static double[] Flat(double[] knots, int degree) =>
        [.. Enumerable.Repeat(knots[0], degree), .. knots, .. Enumerable.Repeat(knots[^1], degree)];

    // The parameters whose use as poles makes a coordinate the parameter itself
    private static double[] Greville(double[] knots, int degree)
    {
        double[] flat = Flat(knots, degree);
        return [.. Enumerable.Range(0, knots.Length - 1 + degree).Select(i => flat.Skip(i + 1).Take(degree).Average())];
    }

    private static NCollection_Array1<int> Mults(int knots, int degree)
    {
        var mults = new NCollection_Array1<int>(1, knots);
        for (int i = 1; i <= knots; i++)
        {
            mults[i] = i == 1 || i == knots ? degree + 1 : 1;
        }
        return mults;
    }

    private static NCollection_Array1<double> Array(double[] values) => NCollection_Array1<double>.From(values);

    private static BSplineCurve2D Graph(double[] knots, Func<double, double> v)
    {
        double[] at = Greville(knots, 3);
        var poles = new NCollection_Array1<Point2D>(1, at.Length);
        for (int i = 0; i < at.Length; i++)
        {
            poles[i + 1] = new Point2D(at[i], v(at[i]));
        }
        return new BSplineCurve2D(poles, Array(knots), Mults(knots.Length, 3), 3);
    }

    // A strip along a path of `spans` cubic spans, its section a parabola or a rational quarter circle
    private static BSplineSurface Strip(double[] knots, Func<double, Point3D> path, double wide, bool rational, double scale, Vector3D shift)
    {
        double[] at = Greville(knots, 3);
        var poles = new NCollection_Array2<Point3D>(1, at.Length, 1, 3);
        var weights = new NCollection_Array2<double>(1, at.Length, 1, 3);
        for (int i = 0; i < at.Length; i++)
        {
            Point3D p = path(at[i]), q = path(at[i] + 1e-4);
            var side = new Vector3D(p, q).Cross(new Vector3D(0, 0, 1)).Normalized();
            Vector3D[] offsets = [side * wide, side * wide + new Vector3D(0, 0, wide), new Vector3D(0, 0, wide)];
            for (int j = 0; j < 3; j++)
            {
                Point3D pole = p + offsets[j];
                poles[i + 1, j + 1] = new Point3D(scale * pole.X + shift.X, scale * pole.Y + shift.Y, scale * pole.Z + shift.Z);
                weights[i + 1, j + 1] = rational && j == 1 ? Math.Sqrt(0.5) : 1;
            }
        }
        return new BSplineSurface(poles, weights, Array(knots), Array([0, 1]), Mults(knots.Length, 3), Mults(2, 2), 3, 2);
    }

    private static Point3D Wave(double t) => new(60 * t, 3 * Math.Sin(20 * t), Math.Cos(13 * t));

    private static Point3D Round(double t) => new(50 * Math.Cos(5 * t), 50 * Math.Sin(5 * t), 0);

    private static Point3D Straight(double t) => new(60 * t, 0, 0);

    private static IEnumerable<Long> Cases(int spans)
    {
        foreach ((string way, Func<double, Point3D> path) in new[] { ("wave", (Func<double, Point3D>)Wave), ("ring", Round), ("straight", Straight) })
        {
            foreach (string kind in new[] { "even", "crowded", "uneven" })
            {
                double[] knots = Knots(spans, kind);
                foreach (bool rational in new[] { false, true })
                {
                    foreach ((string trim, double low, double high, double wave) in new[] { ("noise", 0.0, 1.0, 1e-9), ("rough", 0.01, 0.99, 1e-5), ("waves", 0.2, 0.8, 0.1), ("thin", 0.5, 0.5001, 1e-5) })
                    {
                        foreach ((double scale, double far) in new[] { (1.0, 0.0), (1e-3, 0), (1e3, 0), (1, 1e5) })
                        {
                            if ((scale != 1 || far != 0) && (kind != "uneven" || trim is "rough"))
                            {
                                continue;
                            }
                            Surface surface = Strip(knots, path, way == "ring" ? 0.05 : 1, rational, scale, new Vector3D(far, -far, far / 2));
                            // Noise stays inside the surface
                            double Wavy(double u) => trim == "noise" ? wave * (1 + Math.Sin(400 * u)) : wave * Math.Sin(31 * u);
                            yield return new Long($"{way} {kind} {(rational ? "rational" : "polynomial")} {trim} x{scale:G} far {far:G}", surface, knots,
                                                  Graph(knots, u => low + Wavy(u)), Graph(Knots(spans / 2 + 1, "uneven"), u => high - Wavy(1 - u)),
                                                  trim == "waves" ? (0.43, 0.5, 0.07) : null);
                        }
                    }
                }
            }
        }
    }

    private static Face Made(Long part)
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, part.Surface, 1e-7);
        Wire outer = new();
        builder.MakeWire(ref outer);
        double leftLow = part.Low.Value(0).Y, leftHigh = part.High.Value(0).Y, rightLow = part.Low.Value(1).Y, rightHigh = part.High.Value(1).Y;
        builder.Add(outer, Arc(part.Low, 0, 1));
        builder.Add(outer, Arc(new LineCurve2D(new Point2D(1, rightLow), new Direction2D(0, 1)), 0, rightHigh - rightLow));
        builder.Add(outer, Arc(part.High, 0, 1).Reversed());
        builder.Add(outer, Arc(new LineCurve2D(new Point2D(0, leftLow), new Direction2D(0, 1)), 0, leftHigh - leftLow).Reversed());
        builder.Add(face, outer);
        if (part.Hole is var (u, v, r))
        {
            Wire inner = new();
            builder.MakeWire(ref inner);
            builder.Add(inner, (part.Ring is { } ring ? Arc(ring, 0, 1) : Arc(new CircleCurve2D(new Axis2D(new Point2D(u, v), new Direction2D(1, 0)), r), 0, 2 * Math.PI)).Reversed());
            builder.Add(face, inner);
        }
        return face;

        Edge Arc(Curve2D curve, double first, double last)
        {
            var edge = new Edge();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, curve, face, 1e-7);
            builder.Range(edge, first, last);
            return edge;
        }
    }

    private static readonly (double[] At, double[] Weight) Points = Gauss(24);

    private static (double[], double[]) Gauss(int n)
    {
        var at = new math_Vector(1, n);
        var weight = new math_Vector(1, n);
        NumericTables.GaussPoints(n, at);
        NumericTables.GaussWeights(n, weight);
        return ([.. Enumerable.Range(1, n).Select(i => at.Value(i))], [.. Enumerable.Range(1, n).Select(i => weight.Value(i))]);
    }

    private static double Over(double a, double b, Func<double, double> f)
    {
        double sum = 0;
        for (int i = 0; i < Points.At.Length; i++)
        {
            sum += Points.Weight[i] * f(0.5 * (a + b) + 0.5 * (b - a) * Points.At[i]);
        }
        return 0.5 * (b - a) * sum;
    }

    // The area and the volume about a point, by this file's own integration
    private static (double Area, double Volume) Own(Long part, Point3D about)
    {
        double[] knots = [.. part.Knots, .. Enumerable.Range(1, part.High.KnotCount).Select(i => part.High.Knot(i)), .. Enumerable.Range(1, part.Low.KnotCount).Select(i => part.Low.Knot(i))];
        System.Array.Sort(knots);
        knots = [.. knots.Distinct()];
        double area = 0, volume = 0;
        (double Area, double Volume) Across(double u, double low, double high)
        {
            double a = 0;
            double b = Over(low, high, v =>
            {
                part.Surface.D1(u, v, out Point3D p, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                // Taken with the same points
                a += normal.Magnitude * WeightAt(v, low, high);
                return new Vector3D(about, p).Dot(normal) / 3;
            });
            return (a * 0.5 * (high - low), b);
        }
        double WeightAt(double v, double low, double high)
        {
            double x = (v - 0.5 * (low + high)) / (0.5 * (high - low));
            int nearest = 0;
            for (int i = 1; i < Points.At.Length; i++)
            {
                nearest = Math.Abs(Points.At[i] - x) < Math.Abs(Points.At[nearest] - x) ? i : nearest;
            }
            return Points.Weight[nearest];
        }
        for (int k = 0; k + 1 < knots.Length; k++)
        {
            (double a, double b) = (knots[k], knots[k + 1]);
            for (int i = 0; i < Points.At.Length; i++)
            {
                double u = 0.5 * (a + b) + 0.5 * (b - a) * Points.At[i], w = 0.5 * (b - a) * Points.Weight[i];
                (double sa, double sv) = Across(u, part.Low.Value(u).Y, part.High.Value(u).Y);
                area += w * sa;
                volume += w * sv;
            }
        }
        if (part.Hole is var (cu, cv, r))
        {
            // u = cu + r sin t, so the ends are smooth
            double[] turns = [-Math.PI / 2, .. knots.Where(k => Math.Abs(k - cu) < r).Select(k => Math.Asin((k - cu) / r)), Math.PI / 2];
            for (int k = 0; k + 1 < turns.Length; k++)
            {
                (double a, double b) = (turns[k], turns[k + 1]);
                for (int i = 0; i < Points.At.Length; i++)
                {
                    double t = 0.5 * (a + b) + 0.5 * (b - a) * Points.At[i], half = r * Math.Cos(t), w = 0.5 * (b - a) * Points.Weight[i] * half;
                    (double sa, double sv) = Across(cu + r * Math.Sin(t), cv - half, cv + half);
                    area -= w * sa;
                    volume -= w * sv;
                }
            }
        }
        return (area, volume);
    }

    private static (double Figure, double Stated, double Seconds) Measured(Face face, Point3D about, bool volume, double eps, bool across, bool crowded = true)
    {
        (MeasurementGauss.s_neverAcross, MeasurementGauss.s_neverCrowded) = (!across, !crowded);
        try
        {
            var integrand = new FaceIntegrand(face);
            var domain = new Domain(face);
            long start = Stopwatch.GetTimestamp();
            double stated, figure;
            if (volume)
            {
                var system = new Vinert();
                system.SetLocation(about);
                stated = system.Perform(integrand, domain, eps);
                figure = system.Mass();
            }
            else
            {
                var system = new Sinert();
                system.SetLocation(about);
                stated = system.Perform(integrand, domain, eps);
                figure = system.Mass();
            }
            return (figure, stated, Stopwatch.GetElapsedTime(start).TotalSeconds);
        }
        finally
        {
            (MeasurementGauss.s_neverAcross, MeasurementGauss.s_neverCrowded) = (false, false);
        }
    }

    [Theory]
    [InlineData(40, 1e-6)]
    [InlineData(100, 1e-9)]
    public void Long_faces_measure_as_an_integration_of_ones_own(int spans, double eps)
    {
        double worst = 0, worstAlong = 0, moved = 0;
        int count = 0, over = 0, overAlong = 0, used = 0;
        foreach (Long part in Cases(spans).Where((_, i) => i % Every == 0))
        {
            Face face = Made(part);
            Point3D about = part.Surface.Value(0.5, 0.5) + new Vector3D(0, 0, -1) * part.Surface.Value(0, 0).DistanceTo(part.Surface.Value(1, 0));
            (double area, double volume) = Own(part, about);
            foreach ((bool isVolume, double own) in new[] { (false, area), (true, volume) })
            {
                int before = MeasurementGauss.s_across;
                (double figure, double stated, double seconds) = Measured(face, about, isVolume, eps, across: true);
                used += MeasurementGauss.s_across - before;
                (double along, double statedAlong, double secondsAlong) = Measured(face, about, isVolume, eps, across: false);
                double off = Math.Abs(figure - own) / Math.Abs(own), offAlong = Math.Abs(along - own) / Math.Abs(own);
                (worst, worstAlong, moved) = (Math.Max(worst, off), Math.Max(worstAlong, offAlong), Math.Max(moved, Math.Abs(figure - along) / Math.Abs(own)));
                (count, over, overAlong) = (count + 1, over + (off > Math.Max(stated, 1e-12) ? 1 : 0), overAlong + (offAlong > Math.Max(statedAlong, 1e-12) ? 1 : 0));
                output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"{part.Name} {(isVolume ? "volume" : "area")} {own:R}: across {off:E1} (says {stated:E1}, {1000 * seconds:F1} ms), along {offAlong:E1} (says {statedAlong:E1}, {1000 * secondsAlong:F1} ms)"));
                Assert.True(off <= eps, $"{part.Name}: {figure:R} against {own:R}");
            }
        }
        Assert.True(used > 0.9 * count, $"{used} of {count} integrated across");
        Assert.True(over <= overAlong, $"{over} past what they say, {overAlong} along");
        output.WriteLine($"{count} figures, {used} across: worst across {worst:E2}, along {worstAlong:E2}; moved {moved:E2}; past what they say {over} and {overAlong}");
    }

    // A circle once round from 0 to 1 in `spans` cubics that meet in their tangents, as an intersection's fitted curve is: each
    // within r (2 pi / spans)^4 / 384 of it
    internal static BSplineCurve2D Ring(double u, double v, double r, int spans)
    {
        double[] knots = Knots(spans, "uneven");
        var poles = new NCollection_Array1<Point2D>(1, 3 * spans + 1);
        var mults = new NCollection_Array1<int>(1, spans + 1);
        for (int i = 0; i <= spans; i++)
        {
            (double sin, double cos) = Math.SinCos(2 * Math.PI * knots[i]);
            mults[i + 1] = i == 0 || i == spans ? 4 : 3;
            foreach ((int side, double step) in new[] { (-1, i > 0 ? knots[i] - knots[i - 1] : 0), (0, 0), (1, i < spans ? knots[i + 1] - knots[i] : 0) })
            {
                if (3 * i + side is int at && at >= 0 && at <= 3 * spans)
                {
                    double along = side * 2 * Math.PI * step / 3;
                    poles[at + 1] = new Point2D(u + r * (cos - along * sin), v + r * (sin + along * cos));
                }
            }
        }

        return new BSplineCurve2D(poles, Array(knots), mults, 3);
    }

    // What the rings' own distance from their circles comes to, of these figures
    private const double OfTheRing = 1e-10;

    private static IEnumerable<Long> Crowded(int spans)
    {
        foreach ((string way, Func<double, Point3D> path) in new[] { ("wave", (Func<double, Point3D>)Wave), ("ring", Round) })
        {
            foreach (int faceSpans in new[] { 4, 40 })
            {
                double[] knots = Knots(faceSpans, "uneven");
                foreach (bool rational in new[] { false, true })
                {
                    foreach ((string trim, double low, double wave, double r) in new[] { ("rough", 0.01, 1e-5, 0.0), ("waves", 0.2, 0.1, 0.2), ("pinhole", 0.2, 0.1, 1e-3) })
                    {
                        foreach ((double scale, double far) in trim == "waves" ? new[] { (1.0, 0.0), (1e-3, 0), (1e3, 0), (1, 1e5) } : [(1.0, 0.0)])
                        {
                            Surface surface = Strip(knots, path, way == "ring" ? 0.05 : 1, rational, scale, new Vector3D(far, -far, far / 2));
                            yield return new Long($"{way} {faceSpans} {(rational ? "rational" : "polynomial")} {trim} x{scale:G} far {far:G}", surface, knots,
                                                  Graph(Knots(spans, "uneven"), u => low + wave * Math.Sin(31 * u)),
                                                  Graph(Knots(5, "uneven"), u => 1 - low - wave * Math.Sin(31 * (1 - u))), r > 0 ? (0.43, 0.5, r) : null)
                            {
                                Ring = r > 0 ? Ring(0.43, 0.5, r, spans) : null,
                            };
                        }
                    }
                }
            }
        }
    }

    /// <summary>Decision 89217: an arc of very many spans, as an intersection's fitted curve is, is taken in runs of them.</summary>
    [Theory]
    [InlineData(600, 1e-6)]
    [InlineData(600, 1e-9)]
    public void Arcs_of_very_many_spans_measure_as_an_integration_of_ones_own(int spans, double eps)
    {
        double worst = 0, worstEach = 0, moved = 0;
        int count = 0, over = 0, overEach = 0, used = 0;
        foreach (Long part in Crowded(spans).Where((_, i) => i % Every == 0))
        {
            Face face = Made(part);
            Point3D about = part.Surface.Value(0.5, 0.5) + new Vector3D(0, 0, -1) * part.Surface.Value(0, 0).DistanceTo(part.Surface.Value(1, 0));
            (double area, double volume) = Own(part, about);
            foreach ((bool isVolume, double own) in new[] { (false, area), (true, volume) })
            {
                int before = MeasurementGauss.s_crowded;
                (double figure, double stated, double seconds) = Measured(face, about, isVolume, eps, across: true);
                int runs = MeasurementGauss.s_crowded - before;
                (double each, double statedEach, double secondsEach) = Measured(face, about, isVolume, eps, across: true, crowded: false);
                double off = Math.Abs(figure - own) / Math.Abs(own), offEach = Math.Abs(each - own) / Math.Abs(own);
                (worst, worstEach, moved) = (Math.Max(worst, off), Math.Max(worstEach, offEach), Math.Max(moved, Math.Abs(figure - each) / Math.Abs(own)));
                (count, over, overEach) = (count + 1, over + (off > Math.Max(stated, OfTheRing) ? 1 : 0), overEach + (offEach > Math.Max(statedEach, OfTheRing) ? 1 : 0));
                output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"{part.Name} {(isVolume ? "volume" : "area")} {own:R}: {runs} arcs in runs {off:E1} (says {stated:E1}, {1000 * seconds:F1} ms), each span {offEach:E1} (says {statedEach:E1}, {1000 * secondsEach:F1} ms)"));
                used += runs > 0 ? 1 : 0;
                Assert.True(off <= eps, $"{part.Name}: {figure:R} against {own:R}");
            }
        }

        output.WriteLine($"{count} figures, {used} in runs: worst in runs {worst:E2}, each span {worstEach:E2}; moved {moved:E2}; past what they say {over} and {overEach}");
        Assert.True(used > 0.5 * count, $"{used} of {count} taken in runs");
        Assert.True(over <= overEach, $"{over} past what they say, {overEach} with each span");
    }

    /// <summary>On several threads, and from the evaluations kept while a face was integrated about another point, the same bits.</summary>
    [Fact]
    public void Threads_and_kept_evaluations_give_the_same_bits()
    {
        Face[] faces = [.. Cases(40).Take(12).Concat(Crowded(300).Take(12)).Select(Made)];
        var builder = new BrepBuilder();
        Shell shell = new();
        builder.MakeShell(ref shell);
        foreach (Face face in faces)
        {
            builder.Add(shell, face);
        }

        Shape solid = BRepGPropTestShapes.SolidOf(shell);
        foreach (bool massOnly in new[] { false, true })
        {
            int before = MassPropertiesBuilder.ParallelIntegrationsOnThisThread;
            var (serial, parallel) = (new Properties(), new Properties());
            MassPropertiesBuilder.VolumeProperties(solid, serial, 1e-6, massOnly: massOnly);
            Assert.Equal(before, MassPropertiesBuilder.ParallelIntegrationsOnThisThread);
            using (ParallelVolumes.Use())
            {
                MassPropertiesBuilder.VolumeProperties(solid, parallel, 1e-6, massOnly: massOnly);
            }

            Assert.True(MassPropertiesBuilder.ParallelIntegrationsOnThisThread > before);
            Assert.Equal(BitConverter.DoubleToInt64Bits(serial.Mass()), BitConverter.DoubleToInt64Bits(parallel.Mass()));
            Assert.Equal(serial.CentreOfMass(), parallel.CentreOfMass());
            Assert.Equal(serial.MatrixOfInertia(), parallel.MatrixOfInertia());
        }

        (int across, int crowded, long given) = (MeasurementGauss.s_across, MeasurementGauss.s_crowded, NormalTape.s_given);
        foreach (Face face in faces)
        {
            Point3D first = new(-3, 5, 1), second = new(7, -2, 4);
            NormalTape tape = NormalTape.Rent();
            MassPropertiesBuilder.VolumeAbout(face, first, 1e-6, tape);
            tape.Replay();
            double kept = MassPropertiesBuilder.VolumeAbout(face, second, 1e-6, tape);
            Assert.Equal(BitConverter.DoubleToInt64Bits(MassPropertiesBuilder.VolumeAbout(face, second, 1e-6)), BitConverter.DoubleToInt64Bits(kept));
            NormalTape.Return(tape);
        }

        Assert.True(MeasurementGauss.s_across > across && MeasurementGauss.s_crowded > crowded && NormalTape.s_given > given);
    }

    // A face of one loop of arcs, each forward
    internal static Face Of(Surface surface, params Curve2D[] arcs)
    {
        var builder = new BrepBuilder();
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        foreach (Curve2D arc in arcs)
        {
            var edge = new Edge();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, arc, face, 1e-7);
            builder.Range(edge, arc.FirstParameter, arc.LastParameter);
            builder.Add(wire, edge);
        }

        builder.Add(face, wire);
        return face;
    }

    private static BSplineCurve2D Straight(double u0, double v0, double u1, double v1) =>
        new(NCollection_Array1<Point2D>.From([new Point2D(u0, v0), new Point2D(u1, v1)]), Array([0, 1]), Mults(2, 1), 1);

    /// <summary>
    /// A tube of several spans round, cut by a wavy end: each line across it has the errors of several spans, which splitting the
    /// boundary never lessens. Held to their sum, the arcs were split to the limit, 2,000 intervals for 46.
    /// </summary>
    [Fact]
    public void A_tube_of_several_spans_round_is_not_split_to_the_limit()
    {
        double[] knots = Knots(80, "even"), round = Knots(4, "even"), at = Greville(knots, 3), about = Greville(round, 3);
        var poles = new NCollection_Array2<Point3D>(1, at.Length, 1, about.Length);
        for (int i = 0; i < at.Length; i++)
        {
            for (int j = 0; j < about.Length; j++)
            {
                double a = 1.7 * Math.PI * at[i], b = 2 * Math.PI * about[j], q = 20 + (3 + 0.5 * Math.Sin(4 * a)) * Math.Cos(b);
                poles[i + 1, j + 1] = new Point3D(q * Math.Cos(a), q * Math.Sin(a), 9 * at[i] + 3 * Math.Sin(b));
            }
        }

        var tube = new BSplineSurface(poles, Array(knots), Array(round), Mults(81, 3), Mults(5, 3), 3, 3);
        double[] cut = Knots(40, "even"), along = Greville(cut, 3);
        BSplineCurve2D end = new(NCollection_Array1<Point2D>.From([.. along.Select(t => new Point2D(0.9 + 0.004 * Math.Sin(2 * Math.PI * t), t))]), Array(cut), Mults(41, 3), 3);
        Face face = Of(tube, Straight(0, 0, end.Value(0).X, 0), end, Straight(end.Value(1).X, 1, 0, 1), Straight(0, 1, 0, 0));
        foreach (double eps in new[] { 1e-6, 1e-9 })
        {
            long before = MeasurementGauss.s_arcIntervals;
            (double figure, double stated, _) = Measured(face, new Point3D(), volume: false, eps, across: true);
            long made = MeasurementGauss.s_arcIntervals - before;
            (double each, _, _) = Measured(face, new Point3D(), volume: false, 1e-12, across: false);
            output.WriteLine($"{eps}: {made} intervals, {Math.Abs(figure / each - 1):E1} off, says {stated:E1}");
            Assert.InRange(made, 1, 400);
            Assert.InRange(Math.Abs(figure / each - 1), 0, eps);
            Assert.InRange(stated, 0, eps);
        }
    }

    /// <summary>An arc met after one taken in runs is held to the face's size, not to nought, however small its own part.</summary>
    [Fact]
    public void A_hole_after_an_outline_of_many_spans_is_not_split_to_the_limit()
    {
        var frame = new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        var builder = new BrepBuilder();
        Face face = Of(new CylindricalSurface(frame, 5), Ring(1.5, 0.5, 0.45, 600));
        Wire inner = new();
        builder.MakeWire(ref inner);
        var edge = new Edge();
        builder.MakeEdge(ref edge);
        builder.UpdateEdge(edge, Ring(1.3, 0.4, 0.05, 50), face, 1e-7);
        builder.Range(edge, 0, 1);
        builder.Add(inner, edge.Reversed());
        builder.Add(face, inner);
        foreach (double eps in new[] { 1e-6, 1e-9 })
        {
            long before = MeasurementGauss.s_arcIntervals;
            (double figure, _, _) = Measured(face, new Point3D(), volume: false, eps, across: true);
            Assert.InRange(MeasurementGauss.s_arcIntervals - before, 1, 50 + 600 + 50);
            Assert.InRange(Math.Abs(figure / (5 * Math.PI * (0.45 * 0.45 - 0.05 * 0.05)) - 1), 0, Math.Max(eps, 1e-7)); // The hole's outline is that far from a circle
        }
    }

    /// <summary>Across, a boundary arc is broken at every U span's end it goes over: just over one and back, and at a point looked at.</summary>
    [Fact]
    public void An_arc_that_turns_over_a_spans_end_is_broken_there()
    {
        double[] knots = Knots(20, "even");
        Surface surface = Strip(knots, Wave, 1, rational: false, 1, new Vector3D());
        foreach (double past in new[] { 1e-3, 1e-6, 1e-9 })
        {
            // A bump along the face up to just past the knot at 0.5, its furthest point between two looked at; then one that is at 0.5 half way
            double top = 0.5 + past, turn = 0.53;
            BSplineCurve2D bump = Turning(top, turn), through = new(NCollection_Array1<Point2D>.From([new Point2D(0.48, 0.2), new Point2D(0.52, 0.6)]), Array([0, 1]), Mults(2, 1), 1);
            foreach ((BSplineCurve2D arc, int crossings) in new[] { (bump, 2), (through, 1) })
            {
                var integrand = new FaceIntegrand(Of(surface, arc)) { Across = true };
                var domain = new Domain(integrand.GetFace());
                Assert.True(integrand.Load(domain.Value()));
                double[] breaks = integrand.IntegrationLKnots();
                Assert.Equal(crossings, breaks.Count(t => t > 0 && t < 1 && Math.Abs(arc.Value(t).X - 0.5) < 1e-12));
            }
        }

        // U = top - (t - turn)^2, V from 0.1 to 0.8
        static BSplineCurve2D Turning(double top, double turn)
        {
            double u0 = top - turn * turn, u2 = top - (1 - turn) * (1 - turn);
            return new(NCollection_Array1<Point2D>.From([new Point2D(u0, 0.1), new Point2D(u0 + turn, 0.4), new Point2D(u2, 0.8)]), Array([0, 1]), Mults(2, 2), 2);
        }
    }

    /// <summary>
    /// A boundary that goes past the surface's own range, and knots that differ in width a hundred million times, keep the
    /// integration along, to the bit: past the range the two ways round take different figures, 1e-3 apart here.
    /// </summary>
    [Fact]
    public void Arcs_past_the_surface_and_wild_knots_are_integrated_as_before()
    {
        double[] knots = Knots(40, "even"), wild = [.. Knots(30, "even").Select(t => 0.5 * t), 0.5 + 1e-11, 1];
        BSplineSurface even = Strip(knots, Wave, 1, rational: false, 1, new Vector3D());
        BSplineCurve2D above = Graph(Knots(30, "even"), u => 1 + 1e-3 * (0.4 + Math.Sin(9 * u))), level = Graph(Knots(30, "even"), u => 0.8 + 0.01 * Math.Sin(9 * u));
        var faces = new (string, Face)[]
        {
            ("past", Of(even, Straight(0, 0.2, 1, 0.2), Straight(1, 0.2, 1, above.Value(1).Y), above.Reversed(), Straight(0, above.Value(0).Y, 0, 0.2))),
            ("past by a ring", Of(even, Ring(0.5, 0.5, 0.5 + 1e-3, 600))),
            ("wild", Of(Strip(wild, Wave, 1, rational: false, 1, new Vector3D()), Straight(0, 0.2, 1, 0.2), Straight(1, 0.2, 1, level.Value(1).Y), level.Reversed(), Straight(0, level.Value(0).Y, 0, 0.2))),
        };
        foreach ((string name, Face face) in faces)
        {
            foreach (bool isVolume in new[] { false, true })
            {
                (int across, int crowded) = (MeasurementGauss.s_across, MeasurementGauss.s_crowded);
                (double figure, double stated, _) = Measured(face, new Point3D(1, 2, 3), isVolume, 1e-6, across: true);
                Assert.True(across == MeasurementGauss.s_across && crowded == MeasurementGauss.s_crowded, name);
                Assert.Equal((figure, stated), Measured(face, new Point3D(1, 2, 3), isVolume, 1e-6, across: false, crowded: false) is var (along, said, _) ? (along, said) : default);
            }
        }

        // The same face within the surface is integrated across
        int before = MeasurementGauss.s_across;
        Measured(Of(even, Straight(0, 0.2, 1, 0.2), Straight(1, 0.2, 1, level.Value(1).Y), level.Reversed(), Straight(0, level.Value(0).Y, 0, 0.2)), new Point3D(), volume: false, 1e-6, across: true);
        Assert.True(MeasurementGauss.s_across > before);
    }

    /// <summary>A boundary of a long parameter over a short range is slow all along, and counts all the same.</summary>
    [Fact]
    public void Slow_arcs_count()
    {
        // The plane z = 0 as a spline over 30 spans of U in 1e-8, 60 by 4; the face a strip of it with a wavy side
        const double Range = 1e-8, Long = 1e6;
        double[] knots = [.. Knots(30, "even").Select(t => Range * t)], at = Greville(knots, 3);
        var poles = new NCollection_Array2<Point3D>(1, at.Length, 1, 2);
        for (int i = 0; i < at.Length; i++)
        {
            (poles[i + 1, 1], poles[i + 1, 2]) = (new Point3D(60 * at[i] / Range, 0, 0), new Point3D(60 * at[i] / Range, 4, 0));
        }

        var plane = new BSplineSurface(poles, Array(knots), Array([0, 1]), Mults(31, 3), Mults(2, 1), 3, 1);
        double[] side = [.. Knots(20, "even").Select(t => Long * t)], along = Greville(side, 3);
        double[] heights = [.. along.Select(t => 0.2 + 0.05 * Math.Sin(9 * t / Long))];
        var low = new BSplineCurve2D(NCollection_Array1<Point2D>.From([.. along.Select((t, i) => new Point2D(Range * t / Long, heights[i]))]), Array(side), Mults(21, 3), 3);
        BSplineCurve2D Side(double u0, double v0, double u1, double v1) =>
            new(NCollection_Array1<Point2D>.From([new Point2D(u0, v0), new Point2D(u1, v1)]), Array([0, Long]), Mults(2, 1), 1);
        Face face = Of(plane, low, Side(Range, heights[^1], Range, 0.8), Side(Range, 0.8, 0, 0.8), Side(0, 0.8, 0, heights[0]));

        // The spline's integral over its parameter is its poles', each by its knots' reach: a quarter of it for a cubic
        double[] flat = [side[0], side[0], side[0], .. side, side[^1], side[^1], side[^1]];
        double own = 60 * 4 * (0.8 - heights.Select((h, i) => h * (flat[i + 4] - flat[i]) / 4).Sum() / Long);
        int before = MeasurementGauss.s_across;
        foreach (double eps in new[] { 1e-6, 1e-9 })
        {
            (double figure, _, _) = Measured(face, new Point3D(), volume: false, eps, across: true);
            Assert.InRange(Math.Abs(figure / own - 1), 0, 1e-11);
        }

        Assert.True(MeasurementGauss.s_across > before);
    }

    /// <summary>Faces integrated on several threads at once, each both ways, give the bits they give one after another.</summary>
    [Fact]
    public void Many_at_once_give_the_same_bits()
    {
        Face[] faces = [.. Cases(40).Take(8).Concat(Crowded(300).Take(8)).Select(Made)];
        var serial = faces.Select(Bits).ToArray();
        for (int round = 0; round < 3; round++)
        {
            var parallel = new (long, long, long)[faces.Length * 4];
            Parallel.For(0, parallel.Length, new ParallelOptions { MaxDegreeOfParallelism = 6 }, i => parallel[i] = Bits(faces[i % faces.Length]));
            for (int i = 0; i < parallel.Length; i++)
            {
                Assert.Equal(serial[i % faces.Length], parallel[i]);
            }
        }

        static (long, long, long) Bits(Face face)
        {
            var system = new Vinert();
            system.SetLocation(new Point3D(3, -7, 11));
            system.Perform(new FaceIntegrand(face), new Domain(face), 1e-6);
            Matrix3x3 inertia = system.MatrixOfInertia();
            return (BitConverter.DoubleToInt64Bits(system.Mass()), BitConverter.DoubleToInt64Bits(system.CentreOfMass().X), BitConverter.DoubleToInt64Bits(inertia.Value(1, 2)));
        }
    }

    /// <summary>
    /// A strip folded along its middle, only continuous there, with a round hole through the fold: a line across has a corner as the
    /// hole's edge passes it, so the edge is broken there. Unbroken, two orders agreed 4.5e-8 from a volume said to be within 2e-10.
    /// </summary>
    [Fact]
    public void A_hole_through_a_fold_along_the_face_is_right_to_what_is_said()
    {
        double[] knots = Knots(60, "crowded"), at = Greville(knots, 3), folds = [0, 0.5, 1];
        var poles = new NCollection_Array2<Point3D>(1, at.Length, 1, 3);
        for (int i = 0; i < at.Length; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                poles[i + 1, j + 1] = Wave(at[i]) + new Vector3D(0.2 * j, folds[j] * 4, j == 1 ? 3 : 0);
            }
        }

        var folded = new BSplineSurface(poles, Array(knots), Array(folds), Mults(61, 3), Mults(3, 1), 3, 1);
        foreach (double v in new[] { 0.5, 0.45, 0.31 })
        {
            Face face = Of(folded, Straight(0, 0.01, 0.4, 0.02), Straight(0.4, 0.02, 1, 0.01), Straight(1, 0.01, 1, 0.99), Straight(1, 0.99, 0, 0.99), Straight(0, 0.99, 0, 0.01));
            var builder = new BrepBuilder();
            Wire inner = new();
            builder.MakeWire(ref inner);
            var edge = new Edge();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, Ring(0.6, v, 0.2, 50), face, 1e-7);
            builder.Range(edge, 0, 1);
            builder.Add(inner, edge.Reversed());
            builder.Add(face, inner);
            foreach (bool isVolume in new[] { false, true })
            {
                (double own, _, _) = Measured(face, new Point3D(3, -7, 11), isVolume, 1e-13, across: false);
                int before = MeasurementGauss.s_across;
                (double figure, double stated, _) = Measured(face, new Point3D(3, -7, 11), isVolume, 1e-9, across: true);
                output.WriteLine($"{v} {(isVolume ? "volume" : "area")}: {Math.Abs(figure / own - 1):E1} off, says {stated:E1}");
                Assert.True(MeasurementGauss.s_across > before);
                Assert.InRange(Math.Abs(figure / own - 1), 0, Math.Max(stated, 1e-11));
            }
        }
    }

    /// <summary>
    /// The moments of a face of an outline with one long span among short ones: the mass, of a lower degree, was right to the last
    /// digit while the moments were 1e-5 off. On a cone, sphere or torus no arc is taken in runs.
    /// </summary>
    [Fact]
    public void One_long_span_among_short_ones_keeps_the_moments_right()
    {
        var frame = new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));
        int inRuns = 0;
        var bowl = new NCollection_Array2<Point3D>(1, 4, 1, 4);
        for (int i = 0; i < 16; i++)
        {
            bowl[1 + i / 4, 1 + i % 4] = new Point3D(3 * (i / 4) - 2, 2 * (i % 4) + 0.5 * (i / 4), new[] { 0, 2, -1, 3 }[i / 4] + new[] { 1, 0, 4, 2 }[i % 4]);
        }

        // One polynomial over 20 spans by 15: integrated whole here, with long lines enough for runs, and too few spans to go across
        var spline = new BSplineSurface(bowl, Array([5, 6]), Array([-1, 2]), Mults(2, 3), Mults(2, 3), 3, 3);
        for (int i = 1; i < 20; i++)
        {
            spline.InsertUKnot(5 + i / 20.0, 1, 0);
            if (i < 15)
            {
                spline.InsertVKnot(-1 + i / 5.0, 1, 0);
            }
        }

        foreach (Surface surface in new Surface[] { new ConicalSurface(frame, 0.3, 5), new SphericalSurface(frame, 5), new ToroidalSurface(frame, 9, 3), spline })
        {
            double[] widths = [.. Enumerable.Repeat(0.5 / 999, 500), 0.5, .. Enumerable.Repeat(0.5 / 999, 499)], knots = new double[1001];
            for (int i = 0; i < 1000; i++)
            {
                knots[i + 1] = i == 999 ? 1 : knots[i] + widths[i];
            }

            var ring = new BSplineCurve2D(NCollection_Array1<Point2D>.From([.. Greville(knots, 3).Select(t => new Point2D(5.5 + 0.3 * Math.Cos(2 * Math.PI * (t >= 1 ? 0 : t)), 0.4 + Math.Sin(2 * Math.PI * (t >= 1 ? 0 : t))))]),
                                          Array(knots), Mults(1001, 3), 3);
            Face face = Of(surface, ring);
            double[] own = Own(surface, ring, knots);
            foreach (double eps in new[] { 1e-6, 1e-9 })
            {
                (double off, int runs) = Off(eps, crowded: true);
                (double each, _) = Off(eps, crowded: false);
                output.WriteLine($"{surface.GetType().Name} {eps}: {off:E1} off, {runs} in runs, each span {each:E1}");
                Assert.True(surface is BSplineSurface || runs == 0);
                inRuns += runs;
                Assert.True(off <= 3 * eps || off <= 1.1 * each, $"{surface.GetType().Name} {eps}: {off:E1}, each span {each:E1}");
            }

            // The furthest of the centre and the moments about the origin from this file's own, and the arcs taken in runs
            (double, int) Off(double eps, bool crowded)
            {
                MeasurementGauss.s_neverCrowded = !crowded;
                try
                {
                    int before = MeasurementGauss.s_crowded;
                    var system = new Sinert();
                    system.SetLocation(new Point3D());
                    system.Perform(new FaceIntegrand(face), new Domain(face), eps);
                    Point3D centre = system.CentreOfMass();
                    Matrix3x3 inertia = system.MatrixOfInertia();
                    double off = centre.DistanceTo(new Point3D(own[1] / own[0], own[2] / own[0], own[3] / own[0])) / 5, size = own[4] + own[5] + own[6];
                    double[] square = [own[1] * own[1] / own[0], own[2] * own[2] / own[0], own[3] * own[3] / own[0]];
                    for (int i = 1; i <= 3; i++)
                    {
                        off = Math.Max(off, Math.Abs(inertia.Value(i, i) - (own[3 + i] - square.Sum() + square[i - 1])) / size);
                    }

                    return (off, MeasurementGauss.s_crowded - before);
                }
                finally
                {
                    MeasurementGauss.s_neverCrowded = false;
                }
            }
        }

        Assert.True(inRuns > 0);
    }

    // The area, its first moments and its moments of inertia about the axes, of the inside of a ring on a surface: Green's form, 24 points on
    // each of 64 parts of a long span and along each of 6 parts of each line
    private static double[] Own(Surface surface, BSplineCurve2D ring, double[] knots)
    {
        var sums = new double[7];
        const double From = 5;
        for (int k = 0; k + 1 < knots.Length; k++)
        {
            int parts = knots[k + 1] - knots[k] > 0.1 ? 64 : 1;
            for (int part = 0; part < parts; part++)
            {
                double half = 0.5 * (knots[k + 1] - knots[k]) / parts, middle = knots[k] + (2 * part + 1) * half;
                for (int i = 0; i < Points.At.Length; i++)
                {
                    ring.D1(middle + half * Points.At[i], out Point2D at, out Vector2D step);
                    double w = half * Points.Weight[i] * step.Y, reach = (at.X - From) / 12;
                    for (int j = 0; j < 6; j++)
                    {
                        for (int g = 0; g < Points.At.Length; g++)
                        {
                            surface.D1(From + (2 * j + 1 + Points.At[g]) * reach, at.Y, out Point3D p, out Vector3D du, out Vector3D dv);
                            double a = w * reach * Points.Weight[g] * du.Cross(dv).Magnitude;
                            double[] all = [1, p.X, p.Y, p.Z, p.Y * p.Y + p.Z * p.Z, p.X * p.X + p.Z * p.Z, p.X * p.X + p.Y * p.Y];
                            for (int m = 0; m < 7; m++)
                            {
                                sums[m] += a * all[m];
                            }
                        }
                    }
                }
            }
        }

        return sums;
    }

    /// <summary>
    /// Across, a small gap along U between one arc and the next is added as the line at it: left out, it cost up to a tenth of the
    /// precision and more, unsaid, where the face is long for its parameters.
    /// </summary>
    [Fact]
    public void A_gap_along_a_long_face_costs_nothing_across()
    {
        double[] knots = Knots(200, "even"), at = Greville(knots, 3);
        var poles = new NCollection_Array2<Point3D>(1, at.Length, 1, 2);
        for (int i = 0; i < at.Length; i++)
        {
            double x = 60 * Math.Pow(at[i], 12);
            (poles[i + 1, 1], poles[i + 1, 2]) = (new Point3D(x, 0, 2 * at[i]), new Point3D(x, 5, 2 * at[i]));
        }

        var surface = new BSplineSurface(poles, Array(knots), Array([0, 1]), Mults(201, 3), Mults(2, 1), 3, 1);
        double[] fine = Knots(80, "even");
        BSplineCurve2D low = new(NCollection_Array1<Point2D>.From([.. Greville(fine, 3).Select(t => new Point2D(0.02 + 0.97 * t, 0.2 + 0.02 * Math.Sin(9 * t)))]), Array(fine), Mults(81, 3), 3);
        double end = low.Value(1).Y;
        foreach (double gap in new[] { 1e-7, 1e-9 })
        {
            Face face = Of(surface, low, Straight(0.99 - gap, end, 0.99 - gap, 0.8), Straight(0.99, 0.8, 0.02, 0.8), Straight(0.02, 0.8, 0.02, 0.2));
            int before = MeasurementGauss.s_across;
            (double figure, double stated, _) = Measured(face, new Point3D(), volume: false, 1e-9, across: true);
            Assert.True(MeasurementGauss.s_across > before);
            (double along, _, _) = Measured(face, new Point3D(), volume: false, 1e-11, across: false);
            output.WriteLine($"gap {gap}: {Math.Abs(figure / along - 1):E1} from along, says {stated:E1}");
            Assert.InRange(Math.Abs(figure / along - 1), 0, 2e-11);
        }
    }
}
