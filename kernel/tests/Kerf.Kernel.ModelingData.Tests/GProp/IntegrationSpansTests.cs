// Kerf's own tests, not ported from OCCT.

using System.Diagnostics;
using Kerf.Engine;
using Kerf.Engine.Measurement;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The least gap between a spline's knots is found in one pass over them (decision 89402). It read the curve's knots,
/// which are copied at each reading, twice for every knot: the square of their number, and most of the time of every
/// volume measured on a face whose pcurve came from a walking line of very many points (SolidCore's rig, case 23062).
/// </summary>
public class IntegrationSpansTests
{
    private const int Knots = 300_000;

    // Knots at 0, 1e-13, 1, 2, ...: the least gap is 1e-13, so breaks may come within half of it
    private static (NCollection_Array1<double> Knots, NCollection_Array1<int> Mults) Crowded()
    {
        NCollection_Array1<double> knots = new(1, Knots);
        NCollection_Array1<int> mults = new(1, Knots);
        for (int i = 1; i <= Knots; i++)
        {
            knots[i] = i == 1 ? 0.0 : i == 2 ? 1e-13 : i - 2;
            mults[i] = i == 1 || i == Knots ? 2 : 1;
        }

        return (knots, mults);
    }

    [Fact]
    public void The_least_gap_of_a_pcurve_of_very_many_knots_is_found_in_one_pass()
    {
        (NCollection_Array1<double> knots, NCollection_Array1<int> mults) = Crowded();
        NCollection_Array1<Point2D> poles = new(1, Knots);
        for (int i = 1; i <= Knots; i++)
        {
            poles[i] = new Point2D(i, i % 2);
        }

        BSplineCurve2D curve = new(poles, knots, mults, 1);
        Stopwatch watch = Stopwatch.StartNew();
        double apart = IntegrationSpans.ApartKeeping(curve);
        watch.Stop();

        Assert.Equal(5e-14, apart);
        // One pass is milliseconds; a copy of the knots at each reading was minutes at this count
        Assert.True(watch.Elapsed.TotalSeconds < 20, $"{watch.Elapsed.TotalSeconds:F1} s for {Knots} knots");
    }

    [Fact]
    public void The_least_gap_of_a_curve_of_very_many_knots_is_found_in_one_pass()
    {
        (NCollection_Array1<double> knots, NCollection_Array1<int> mults) = Crowded();
        NCollection_Array1<Point3D> poles = new(1, Knots);
        for (int i = 1; i <= Knots; i++)
        {
            poles[i] = new Point3D(i, i % 2, 0);
        }

        BSplineCurve3D curve = new(poles, knots, mults, 1);
        Stopwatch watch = Stopwatch.StartNew();
        double apart = IntegrationSpans.ApartKeeping(curve);
        watch.Stop();

        Assert.Equal(5e-14, apart);
        Assert.True(watch.Elapsed.TotalSeconds < 20, $"{watch.Elapsed.TotalSeconds:F1} s for {Knots} knots");
    }

    [Fact]
    public void Knots_evenly_apart_keep_the_usual_gap()
    {
        NCollection_Array1<Point2D> poles = NCollection_Array1<Point2D>.From(new[] { new Point2D(0, 0), new Point2D(1, 1), new Point2D(2, 0) });
        BSplineCurve2D curve = new(poles, NCollection_Array1<double>.From(new[] { 0.0, 0.5, 1.0 }), NCollection_Array1<int>.From(new[] { 2, 1, 2 }), 1);

        Assert.Equal(1e-12, IntegrationSpans.ApartKeeping(curve));
    }
}
