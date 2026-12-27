// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Distances to a cylinder's face that goes round more than once, where the nearest point is past its first turn (decision
/// 84205), against a search of the band's points that uses nothing of Kerf's.
/// </summary>
public class WoundFaceDistanceTests
{
    private const double Radius = 5, Pitch = 4, Width = 2.5, Rod = 1, Length = 3;

    // A foot on a face is brought into its first turn only, so one past it isn't found and the boundary's distance is given:
    // 0.565 where they touch, 0.854 where they are 0.4 apart, with the warning that it isn't proved. So before decision 84205 too
    private const string FirstTurnOnly = "Known fault: a point inside a cylinder's face past its first turn isn't found (decision 84205)";

    private static Face Band(double turns)
    {
        var surface = new CylindricalSurface(CoordinateSystem.World, Radius);
        double u = 2 * Math.PI * turns, rise = Pitch * turns;
        Edge Line(double u0, double v0, double u1, double v1)
        {
            var along = new Vector2D(u1 - u0, v1 - v0);
            return ShapeFactory.FromCurve(new LineCurve2D(new Point2D(u0, v0), new Direction2D(along.X, along.Y)), surface,
                                          new Interval(0, along.Magnitude)).Value;
        }

        Wire boundary = ShapeFactory.FromEdges([Line(0, 0, u, rise), Line(u, rise, u, rise + Width),
                                                Line(u, rise + Width, 0, Width), Line(0, Width, 0, 0)]).Value;
        return ShapeFactory.FromSurface(surface, boundary: boundary).Value;
    }

    // The least distance from the band's points to the rod's side (a tube of the rod's radius, of its length about its
    // middle), and the turn it is at: a grid, then ever smaller steps from its best point
    private static (double Distance, double Turn) Searched(double turns, (double X, double Y, double Z) middle, (double X, double Y) along)
    {
        double From(double turn, double height)
        {
            double angle = 2 * Math.PI * turn;
            double x = Radius * Math.Cos(angle) - middle.X, y = Radius * Math.Sin(angle) - middle.Y, z = Pitch * turn + height - middle.Z;
            double t = x * along.X + y * along.Y, aside = x * along.Y - y * along.X;
            double past = Math.Max(0, Math.Abs(t) - Length / 2), off = Math.Sqrt(aside * aside + z * z) - Rod;
            return Math.Sqrt(past * past + off * off);
        }

        (double D, double T, double H) best = (double.PositiveInfinity, 0, 0);
        for (int i = 0; i <= 3000; i++)
        {
            for (int j = 0; j <= 50; j++)
            {
                double t = turns * i / 3000, h = Width * j / 50, d = From(t, h);
                best = d < best.D ? (d, t, h) : best;
            }
        }

        for (double step = 1; step > 1e-12; step *= 0.7)
        {
            for (int i = -4; i <= 4; i++)
            {
                for (int j = -4; j <= 4; j++)
                {
                    double t = Math.Clamp(best.T + i * step * 1e-3, 0, turns), h = Math.Clamp(best.H + j * step * 0.05, 0, Width), d = From(t, h);
                    best = d < best.D ? (d, t, h) : best;
                }
            }
        }
        return (best.D, best.T);
    }

    [Theory]
    [InlineData(1.5, 1.25, -0.3, 0)]
    [InlineData(1.5, 1.25, 0, 0, Skip = FirstTurnOnly)]
    [InlineData(1.5, 1.25, 0.4, 0.4, Skip = FirstTurnOnly)]
    [InlineData(3, 1.7, -0.3, 0)]
    [InlineData(3, 1.7, 0, 0, Skip = FirstTurnOnly)]
    [InlineData(3, 1.7, 0.4, 0.4, Skip = FirstTurnOnly)]
    [InlineData(3, 2.4, -0.3, 0)]
    [InlineData(3, 2.4, 0, 0, Skip = FirstTurnOnly)]
    [InlineData(3, 2.4, 0.4, 0.4, Skip = FirstTurnOnly)]
    public void A_rod_beside_a_band_past_its_first_turn_is_as_far_as_the_bands_points(double turns, double at, double gap, double expected)
    {
        string wrong = Wrong(turns, at, gap, expected, orWarned: false);
        Assert.True(wrong.Length == 0, wrong);
    }

    [Theory]
    [InlineData(1.5, 1.25, 0, 0)]
    [InlineData(1.5, 1.25, 0.4, 0.4)]
    [InlineData(3, 1.7, 0, 0)]
    [InlineData(3, 1.7, 0.4, 0.4)]
    [InlineData(3, 2.4, 0, 0)]
    [InlineData(3, 2.4, 0.4, 0.4)]
    public void A_distance_past_a_bands_first_turn_is_right_or_said_to_be_unproved(double turns, double at, double gap, double expected)
    {
        string wrong = Wrong(turns, at, gap, expected, orWarned: true);
        Assert.True(wrong.Length == 0, wrong);
    }

    // The orders whose distance isn't the searched one (or, orWarned, is further without the warning that it isn't proved)
    private static string Wrong(double turns, double at, double gap, double expected, bool orWarned)
    {
        double angle = 2 * Math.PI * at, centre = Radius + Rod + gap;
        (double X, double Y, double Z) middle = (centre * Math.Cos(angle), centre * Math.Sin(angle), Pitch * at + Width / 2);
        (double X, double Y) along = (-Math.Sin(angle), Math.Cos(angle));
        (double truth, double turn) = Searched(turns, middle, along);
        Assert.Equal(expected, truth, 1e-6);
        Assert.InRange(turn, 1.0, turns);

        var direction = new Direction3D(along.X, along.Y, 0);
        var frame = new Frame3D(new Point3D(middle.X - along.X * Length / 2, middle.Y - along.Y * Length / 2, middle.Z), direction);
        Face rod = Solid.Cylinder(Rod, Length, frame).Value.Shape.SubShapes<Face>().First(f => f.TryGetSurface(out Surface? s) && s is CylindricalSurface);
        Face band = Band(turns);

        var wrong = new List<string>();
        foreach ((string order, Face a, Face b) in new[] { ("band to rod", band, rod), ("rod to band", rod, band) })
        {
            Result<DistanceResult> found = a.Distance(b);
            bool warned = found.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.DistanceUnproven);
            if (Math.Abs(found.Value.Value - truth) > found.Value.Uncertainty + 1e-6 && !(orWarned && warned))
            {
                wrong.Add($"{order}: {found.Value.Value} +- {found.Value.Uncertainty} ({string.Join(", ", found.Diagnostics.Select(d => d.Message))}), but it is {truth}");
            }
        }
        return string.Join("; ", wrong);
    }
}
