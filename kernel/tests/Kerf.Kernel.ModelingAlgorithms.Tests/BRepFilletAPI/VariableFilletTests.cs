// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>Fillets whose radius follows a <see cref="RadiusLaw"/> (lane VRF), against closed forms worked out in
/// <see cref="VariableRound"/>, with SolidCore's recorded values (its oracle's cases 77 to 81) as a second check.</summary>
public class VariableFilletTests(ITestOutputHelper output)
{
    private static readonly double[] Case81Knots = [0, 0, 0, 0, 0.25, 0.6, 1, 1, 1, 1], Case81Radii = [2, 5, 1.5, 4, 1, 3];

    private static Shape Box(double x, double y, double z) => Solid.Box(x, y, z).Value.Shape;

    // The edge through a point, its direction along +X (or as given)
    private static Edge EdgeAt(Shape shape, Point3D at, Vector3D? along = null)
    {
        Vector3D way = along ?? new Vector3D(1, 0, 0);
        foreach (Edge edge in shape.AllEdges())
        {
            var curve = new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            for (int i = 0; i <= 200; i++)
            {
                double t = a + (b - a) * i / 200;
                if (curve.Value(t).DistanceTo(at) < 1e-6 * Math.Max(1, (b - a)))
                {
                    curve.D1(t, out _, out Vector3D d);
                    bool forward = d.Dot(way) > 0 == (edge.Orientation == Orientation.Forward);
                    return forward ? edge : (Edge)((Shape)edge).Reversed();
                }
            }
        }
        throw new InvalidOperationException($"no edge at {at}");
    }

    [Fact]
    public void The_closed_forms_agree_with_SolidCore_and_with_each_other()
    {
        double cone = VariableRound.Linear(2, 5, 40, Math.PI / 2).Volume;
        Assert.Equal(24000 - 23888.613525715446, cone, 1e-6);
        Assert.Equal(cone, VariableRound.Volume(x => 2 + 3 * x / 40, _ => 3.0 / 40, [0, 40], Math.PI / 2), 1e-6);
        Assert.Equal(24000 - 23954.36853310061, VariableRound.Linear(4, 0, 40, Math.PI / 2).Volume, 1e-6);
        RadiusLaw law = RadiusLaw.Spline(3, Case81Knots, Case81Radii);
        Assert.Equal(24000 - 23934.448277244028, OfLaw(law, 40, Math.PI / 2), 1e-4);
    }

    private static double OfLaw(RadiusLaw law, double length, double alpha)
    {
        double R(double x) => law.RadiusAt(Math.Clamp(x / length, 0, 1))!.Value;
        double e = 1e-6;
        double Slope(double x) => (R(Math.Min(x + e * length, length)) - R(Math.Max(x - e * length, 0))) / (Math.Min(x + e * length, length) - Math.Max(x - e * length, 0));
        double[] pieces = [.. law.Knots.Distinct().SelectMany(static (k, i) => new[] { k }).Select(k => k * length)];
        double[] finer = [.. pieces.Zip(pieces.Skip(1)).SelectMany(static p => Enumerable.Range(0, 3).Select(i => p.First + (p.Second - p.First) * i / 3)), length];
        return VariableRound.Volume(R, Slope, finer, alpha);
    }

    private (double Volume, double Area) Built(Shape shape, IEnumerable<EdgeFillet> specs, double? expected = null)
    {
        Result<ShapeWithHistory<Shape>> made = shape.Fillet(specs);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics.Select(d => $"{d.Code}: {d.Message}")));
        Shape result = made.Value.Shape;
        Assert.True(result.Validate().IsValid);
        double volume = result.IntegrateVolume(new MassOptions { Tolerance = 1e-12 }).Value, area = result.IntegrateArea(new MassOptions { Tolerance = 1e-10 }).Value;
        output.WriteLine($"volume {volume:R} expected {expected:R} off {volume - expected:G3}; faces {result.AllFaces().Length}; warnings {string.Join("; ", made.Diagnostics.Select(d => d.TryGetValue("deviation", out double off) ? $"measured {off:G3}" : $"{d.Code}: {d.Message}"))}");
        if (expected is { } e0 && Math.Abs(volume - e0) > 1)
        {
            foreach (Face f in made.Value.History.Generated(specs.First().Edge).Select(g => (Face)g))
            {
                var fs = new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(f);
                Kerf.Engine.Topology.Tools.BrepTools.UVBounds(f, out double u1, out double u2, out double v1, out double v2);
                output.WriteLine($"  {fs.GetType()} u {u1:G5}..{u2:G5} v {v1:G5}..{v2:G5}");
                for (int i = 0; i <= 8; i++)
                {
                    foreach (bool alongU in new[] { true, false })
                    {
                        Point3D a = alongU ? fs.Value(u1 + (u2 - u1) * i / 8, v1) : fs.Value(u1, v1 + (v2 - v1) * i / 8);
                        output.WriteLine($"   {(alongU ? "u" : "v")} {i} ({a.X:F4}, {a.Y:F4}, {a.Z:F4})");
                    }
                }
            }
        }
        return (volume, area);
    }

    private static readonly Shape Prism80 = Prism([(0, 0), (40, 0), (40, 2), (0, 20)], 15);

    private static Shape Prism((double X, double Y)[] corners, double height)
    {
        Wire outline = Wire.Polygon([.. corners.Select(c => new Point3D(c.X, c.Y, 0))], closed: true).Value;
        return Face.FromWire(outline).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;
    }

    [Fact]
    public void Probe()
    {
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        void Try(string name, Func<(double, double)> run)
        {
            output.WriteLine(name);
            var seen = new HashSet<string>();
            void Hear(object? sender, System.Runtime.ExceptionServices.FirstChanceExceptionEventArgs e)
            {
                string trace = string.Join("\n", new System.Diagnostics.StackTrace(1, false).ToString().Split('\n').Where(l => l.Contains("Kerf")).Take(7));
                if (seen.Count < 6 && seen.Add(e.Exception.Message))
                {
                    output.WriteLine($" ! {e.Exception.GetType().Name} {e.Exception.Message}\n{trace}");
                }
            }
            AppDomain.CurrentDomain.FirstChanceException += Hear;
            try
            {
                run();
            }
            catch (Exception e)
            {
                output.WriteLine("  " + e.GetType().Name + " " + e.Message[..Math.Min(600, e.Message.Length)]);
            }
            finally
            {
                AppDomain.CurrentDomain.FirstChanceException -= Hear;
            }
        }
        Try("77", () => Built(box, [new EdgeFillet(edge, 2, 5)], 23888.613525715446));
        Try("77r", () => Built(box, [new EdgeFillet((Edge)((Shape)edge).Reversed(), 5, 2)], 23888.613525715446));
        Try("78", () => Built(box, [new EdgeFillet(edge, 4, 0)], 23954.36853310061));
        Try("78b", () => Built(box, [new EdgeFillet(edge, 0, 4)], 23954.36853310061));
        Try("81", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.Spline(3, Case81Knots, Case81Radii))], 23934.448277244028));
        Try("smooth to 0", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.Smooth(4, 0))], 24000 - OfLaw(RadiusLaw.Smooth(4, 0), 40, Math.PI / 2)));
        Try("spline to 0 at both", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [0, 5, 0]))], 24000 - OfLaw(RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [0, 5, 0]), 40, Math.PI / 2)));
        // Scales and far off
        foreach (double k in new[] { 1e-3, 1e3 })
        {
            Shape scaled = Box(40 * k, 30 * k, 20 * k);
            Try($"77 x {k}", () => Built(scaled, [new EdgeFillet(EdgeAt(scaled, new Point3D(20 * k, 0, 20 * k)), 2 * k, 5 * k)], 23888.613525715446 * k * k * k));
            Try($"78 x {k}", () => Built(scaled, [new EdgeFillet(EdgeAt(scaled, new Point3D(20 * k, 0, 20 * k)), 4 * k, 0)], 23954.36853310061 * k * k * k));
            Try($"81 x {k}", () => Built(scaled, [EdgeFillet.Along(EdgeAt(scaled, new Point3D(20 * k, 0, 20 * k)), RadiusLaw.Spline(3, Case81Knots, Case81Radii.Select(r => r * k)))], 23934.448277244028 * k * k * k));
        }
        Shape far = Solid.Box(40, 30, 20, new Frame3D(new Point3D(1e6, -2e6, 3e6), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Try("77 far", () => Built(far, [new EdgeFillet(EdgeAt(far, new Point3D(1e6 + 20, -2e6, 3e6 + 20)), 2, 5)], 23888.613525715446));
        // Concave: a step's inner edge, at a right angle: the ball adds what it takes off a convex one
        Shape step = Box(40, 30, 10).Fuse(Box(40, 10, 30)).Value.Shape;
        Try("concave 2 to 5", () => Built(step, [new EdgeFillet(EdgeAt(step, new Point3D(20, 10, 10)), 2, 5)], 40 * 30 * 10 + 40 * 10 * 20 + VariableRound.Linear(2, 5, 40, Math.PI / 2).Volume));
        Try("concave 4 to 0", () => Built(step, [new EdgeFillet(EdgeAt(step, new Point3D(20, 10, 10)), 4, 0)], 40 * 30 * 10 + 40 * 10 * 20 + VariableRound.Linear(4, 0, 40, Math.PI / 2).Volume));
        // A disc's rim, all round
        Shape disc = Solid.Cylinder(20, 10).Value.Shape;
        RadiusLaw wave = RadiusLaw.Spline(3, [0, 0, 0, 0, 0.25, 0.5, 0.75, 1, 1, 1, 1], [2, 2, 2.5, 4, 2.5, 2, 2]);
        double length = 40 * Math.PI;
        VariableRound.Frame Rim(double w) => new(new Point3D(20 * Math.Cos(w / 20), 20 * Math.Sin(w / 20), 10), new Vector3D(-Math.Cos(w / 20), -Math.Sin(w / 20), 0), new Vector3D(0, 0, -1), 1.0 / 20);
        double Around(double w) => wave.RadiusAt(Math.Clamp(w / length - Math.Floor(w / length), 0, 1))!.Value;
        double rim = VariableRound.Chain(Rim, Around, [0, length / 4, length / 2, 3 * length / 4, length], -length, 2 * length);
        Try("rim", () => Built(disc, [EdgeFillet.Along(EdgeAt(disc, new Point3D(20, 0, 10), new Vector3D(0, 1, 0)), wave)], Math.PI * 4000 - rim));
        // A box with one upright edge rounded at 5: line, arc, line
        Shape rounded = Box(20, 15, 10);
        rounded = rounded.Fillet([EdgeAt(rounded, new Point3D(20, 15, 5), new Vector3D(0, 0, 1))], 5).Value.Shape;
        double all = 15 + 2.5 * Math.PI + 10;
        VariableRound.Frame Bend(double w) => w < 15 ? new(new Point3D(w, 15, 10), new Vector3D(0, -1, 0), new Vector3D(0, 0, -1), 0)
            : w < 15 + 2.5 * Math.PI ? new(new Point3D(15 + 5 * Math.Sin((w - 15) / 5), 10 + 5 * Math.Cos((w - 15) / 5), 10), new Vector3D(-Math.Sin((w - 15) / 5), -Math.Cos((w - 15) / 5), 0), new Vector3D(0, 0, -1), 0.2)
            : new(new Point3D(20, 10 - (w - 15 - 2.5 * Math.PI), 10), new Vector3D(-1, 0, 0), new Vector3D(0, 0, -1), 0);
        foreach ((double a, double b) in new[] { (1.0, 2.0), (1.0, 4.0), (3.0, 0.0), (0.0, 3.0) })
        {
            double off = VariableRound.Chain(Bend, w => Math.Max(a + (b - a) * w / all, 0), [0, 7.5, 13, 15, 17, 15 + 1.25 * Math.PI, 13 + 2.5 * Math.PI, 15 + 2.5 * Math.PI, 17 + 2.5 * Math.PI, all], -10, all + 10);
            Try($"bend {a} {b}", () => Built(rounded, [new EdgeFillet(EdgeAt(rounded, new Point3D(7.5, 15, 10)), a, b)], 3000 - (1 - Math.PI / 4) * 25 * 10 - off));
            // From the chain's other edge, running the other way
            Try($"bend {b} {a} from the far edge", () => Built(rounded, [new EdgeFillet(EdgeAt(rounded, new Point3D(20, 5, 10), new Vector3D(0, 1, 0)), b, a)], 3000 - (1 - Math.PI / 4) * 25 * 10 - off));
        }
        Try("79", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.ChordWidth(4))], 23931.327412287184));
        Try("80", () => Built(Prism80, [EdgeFillet.Along(EdgeAt(Prism80, new Point3D(20, 0, 15)), RadiusLaw.TaperToFit(3))], 6526.062879846153));
        Try("taper that fits", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.TaperToFit(3))], 24000 - (1 - Math.PI / 4) * 9 * 40));
        Try("too large", () => Built(Prism80, [new EdgeFillet(EdgeAt(Prism80, new Point3D(20, 0, 15)), 2, 3)]));
        Try("just fits", () => Built(Prism80, [new EdgeFillet(EdgeAt(Prism80, new Point3D(20, 0, 15)), 2, 1.999)]));
        Try("too large too", () => Built(box, [new EdgeFillet(edge, 2, 21)]));
        Try("polyline law", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2, 4, 1]))], 24000 - OfLaw(RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2, 4, 1]), 40, Math.PI / 2)));
    }
}
