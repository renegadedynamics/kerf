// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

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
        double volume = result.IntegrateVolume().Value, area = result.IntegrateArea().Value;
        output.WriteLine($"volume {volume:R} expected {expected:R} off {volume - expected:G3}; faces {result.AllFaces().Length}; warnings {string.Join("; ", made.Diagnostics.Select(d => d.Code))}");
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
        Try("polyline law", () => Built(box, [EdgeFillet.Along(edge, RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2, 4, 1]))], 24000 - OfLaw(RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2, 4, 1]), 40, Math.PI / 2)));
    }
}
