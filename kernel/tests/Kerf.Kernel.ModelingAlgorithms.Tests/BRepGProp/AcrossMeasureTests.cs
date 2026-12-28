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

    static AcrossMeasureTests() => MeasurementGauss.s_counting = true;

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
    [InlineData(24, 1e-6)]
    [InlineData(40, 1e-6)]
    [InlineData(40, 1e-9)]
    public void Long_faces_measure_as_an_integration_of_ones_own(int spans, double eps)
    {
        double worst = 0, worstAlong = 0, moved = 0;
        int count = 0, over = 0, overAlong = 0;
        foreach (Long part in Cases(spans).Where((_, i) => i % Every == 0))
        {
            Face face = Made(part);
            Point3D about = part.Surface.Value(0.5, 0.5) + new Vector3D(0, 0, -1) * part.Surface.Value(0, 0).DistanceTo(part.Surface.Value(1, 0));
            (double area, double volume) = Own(part, about);
            foreach ((bool isVolume, double own) in new[] { (false, area), (true, volume) })
            {
                int before = MeasurementGauss.s_across;
                (double figure, double stated, double seconds) = Measured(face, about, isVolume, eps, across: true);
                Assert.True(MeasurementGauss.s_across > before, $"{part.Name}: not integrated across");
                (double along, double statedAlong, double secondsAlong) = Measured(face, about, isVolume, eps, across: false);
                double off = Math.Abs(figure - own) / Math.Abs(own), offAlong = Math.Abs(along - own) / Math.Abs(own);
                (worst, worstAlong, moved) = (Math.Max(worst, off), Math.Max(worstAlong, offAlong), Math.Max(moved, Math.Abs(figure - along) / Math.Abs(own)));
                (count, over, overAlong) = (count + 1, over + (off > Math.Max(stated, 1e-12) ? 1 : 0), overAlong + (offAlong > Math.Max(statedAlong, 1e-12) ? 1 : 0));
                output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"{part.Name} {(isVolume ? "volume" : "area")} {own:R}: across {off:E1} (says {stated:E1}, {1000 * seconds:F1} ms), along {offAlong:E1} (says {statedAlong:E1}, {1000 * secondsAlong:F1} ms)"));
                Assert.True(off <= eps, $"{part.Name}: {figure:R} against {own:R}");
            }
        }
        Assert.True(over <= overAlong, $"{over} past what they say, {overAlong} along");
        output.WriteLine($"{count} figures: worst across {worst:E2}, along {worstAlong:E2}; moved {moved:E2}; past what they say {over} and {overAlong}");
    }

    // A circle once round from 0 to 1 in `spans` cubics that meet in their tangents, as an intersection's fitted curve is: each
    // within r (2 pi / spans)^4 / 384 of it
    private static BSplineCurve2D Ring(double u, double v, double r, int spans)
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
        int count = 0, over = 0, overEach = 0;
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
                Assert.True(runs > 0, $"{part.Name}: no arc taken in runs");
                Assert.True(off <= eps, $"{part.Name}: {figure:R} against {own:R}");
            }
        }

        output.WriteLine($"{count} figures: worst in runs {worst:E2}, each span {worstEach:E2}; moved {moved:E2}; past what they say {over} and {overEach}");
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
}
