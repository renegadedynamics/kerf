// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Plate;
using Kerf.Engine.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Kerf's measure of how far a plate's free polynomial can move its surface within the constraints' tolerances
/// (decision 89001).
/// </summary>
public class PlateIndeterminacyTests
{
    private const double Tolerance = 1e-4;

    private static PlateSolver Solved(IEnumerable<Xy> points, Func<Xy, double> z, int order)
    {
        var plate = new PlateSolver();
        foreach (Xy p in points)
        {
            plate.Load(new PinpointConstraint(p, new Xyz(0, 0, z(p)), 0, 0));
        }
        plate.SolveTI(order, 1.0);
        Assert.True(plate.IsDone);
        return plate;
    }

    private static IEnumerable<Xy> Circle(int n, double radius, Func<int, double>? wobble = null)
        => Enumerable.Range(0, n).Select(k =>
        {
            double t = 2 * Math.PI * k / n, r = radius * (1 + (wobble?.Invoke(k) ?? 0));
            return new Xy(r * Math.Cos(t), r * Math.Sin(t));
        });

    private static IEnumerable<Xy> Square(double half)
    {
        for (int k = 0; k < 10; k++)
        {
            double s = -half + 2 * half * k / 10;
            yield return new Xy(s, -half);
            yield return new Xy(half, s);
            yield return new Xy(-s, half);
            yield return new Xy(-half, -s);
        }
    }

    [Fact]
    public void Points_on_a_circle_leave_an_order_3_plates_quadratic_undetermined()
    {
        PlateIndeterminacy exact = Solved(Circle(24, 10), p => 0.02 * (p.X() * p.X() - p.Y() * p.Y()), 3)
            .MeasureIndeterminacy(Tolerance, 0.01);
        Assert.True(exact.Spread > 1e6 * Tolerance, $"spread {exact.Spread}");
        Assert.True(double.IsPositiveInfinity(exact.SpreadBound));

        // a ten-thousandth off the circle: determined, but only to thousands of tolerances, and the further off, the
        // better (the witness falls as the distance from the conic grows)
        double near = Solved(Circle(24, 10, k => 1e-4 * (k % 2 == 0 ? 1 : -1)), p => 0.02 * (p.X() * p.X() - p.Y() * p.Y()), 3)
            .MeasureIndeterminacy(Tolerance, 0.01).Spread;
        double far = Solved(Circle(24, 10, k => 1e-2 * (k % 2 == 0 ? 1 : -1)), p => 0.02 * (p.X() * p.X() - p.Y() * p.Y()), 3)
            .MeasureIndeterminacy(Tolerance, 0.01).Spread;
        Assert.InRange(near, 1e3 * Tolerance, 1e6 * Tolerance);
        Assert.InRange(far, Tolerance, near / 10);
    }

    [Fact]
    public void What_a_plate_owes_to_its_unsettled_quadratic_is_none_for_flat_data_and_most_of_a_near_circle_saddle()
    {
        // flat data on a circle: the quadratic is as free as ever, but nothing pulls the plate along it
        PlateIndeterminacy flat = Solved(Circle(24, 10), p => 0, 3).MeasureIndeterminacy(Tolerance, 0.01, 10 * Tolerance);
        Assert.True(flat.Spread > 1e6 * Tolerance, $"spread {flat.Spread}");
        Assert.True(flat.Realized <= Tolerance, $"realized {flat.Realized}");

        // a cubic ring up to a ten-thousandth off the circle, unevenly: the solved plate leans on the unsettled quadratic
        // far past tolerance (a quadratic ring, which the plate reproduces exactly, wouldn't)
        PlateIndeterminacy saddle = Solved(Circle(24, 10, k => 1e-4 * Math.Sin(1.7 * k)), p => 1e-3 * p.X() * p.X() * p.X(), 3)
            .MeasureIndeterminacy(Tolerance, 0.01, 10 * Tolerance);
        Assert.True(saddle.Realized > 100 * Tolerance, $"realized {saddle.Realized}");

        // a square settles the quadratic: no direction is unsettled, so nothing is owed to one
        PlateIndeterminacy square = Solved(Square(10), p => 0.01 * (p.X() * p.X() - p.Y() * p.Y()), 3).MeasureIndeterminacy(Tolerance, 0.01, 10 * Tolerance);
        Assert.Equal(0, square.Realized);
    }

    [Fact]
    public void A_tangency_on_a_short_arc_only_still_leaves_the_quadratic_unsettled()
    {
        // the cubic ring near the circle, with its slope along the circle given at three points on a 1-degree arc: the
        // free quadratic x^2 + y^2 - r^2 barely slopes along the circle there, so they pin it only weakly, and judged as
        // precisely as a value over the half side (review 1), it stays unsettled, and the plate still leans on it
        var plate = new PlateSolver();
        foreach (Xy p in Circle(24, 10, k => 1e-4 * Math.Sin(1.7 * k)))
        {
            plate.Load(new PinpointConstraint(p, new Xyz(0, 0, 1e-3 * p.X() * p.X() * p.X()), 0, 0));
        }
        foreach (double degrees in new[] { 0.0, 0.5, 1 })
        {
            double t = degrees * Math.PI / 180;
            var p = new Xy(10 * Math.Cos(t), 10 * Math.Sin(t));
            plate.Load(new PinpointConstraint(p, new Xyz(0, 0, 0), 0, 1)); // d/dv, nearly along the circle near (10, 0)
        }
        plate.SolveTI(3, 1.0);
        Assert.True(plate.IsDone);
        PlateIndeterminacy weak = plate.MeasureIndeterminacy(Tolerance, 0.01, 10 * Tolerance);
        Assert.True(weak.Realized > 10 * Tolerance, $"realized {weak.Realized}");
    }

    [Fact]
    public void Points_on_a_circle_determine_an_order_2_plate_and_a_square_an_order_3_one()
    {
        // order 2's free polynomial is linear: a circle pins it, and the witness is the constant, one tolerance
        PlateIndeterminacy circle2 = Solved(Circle(24, 10), p => 0.02 * p.X() * p.Y(), 2).MeasureIndeterminacy(Tolerance, 0.01);
        Assert.Equal(Tolerance, circle2.Spread, 1e-9);
        PlateIndeterminacy square3 = Solved(Square(10), p => 0.01 * (p.X() * p.X() - p.Y() * p.Y()), 3).MeasureIndeterminacy(Tolerance, 0.01);
        Assert.InRange(square3.Spread, Tolerance, 5 * Tolerance);
        Assert.True(square3.SpreadBound >= square3.Spread / 3 && double.IsFinite(square3.SpreadBound));
    }

    [Fact]
    public void Collinear_points_leave_an_order_2_plates_slope_undetermined()
    {
        PlateIndeterminacy line = Solved(Enumerable.Range(0, 20).Select(k => new Xy(k, 0)), p => 0.1 * p.X(), 2)
            .MeasureIndeterminacy(Tolerance, 0.01);
        Assert.True(line.Spread > 1e6 * Tolerance, $"spread {line.Spread}");
        PlateIndeterminacy zigzag = Solved(Enumerable.Range(0, 20).Select(k => new Xy(k, k % 2)), p => 0.1 * p.X(), 2)
            .MeasureIndeterminacy(Tolerance, 0.01);
        Assert.Equal(Tolerance, zigzag.Spread, 1e-9);
    }

    [Fact]
    public void The_measure_does_not_depend_on_the_plates_scale_turn_or_place()
    {
        static double Spread(double scale, double turn, double shift)
        {
            double c = Math.Cos(turn), s = Math.Sin(turn);
            IEnumerable<Xy> pts = Circle(30, 10, k => 0.05 * Math.Cos(3 * 2 * Math.PI * k / 30))
                .Select(p => new Xy(scale * (c * p.X() - s * p.Y()) + shift, scale * (s * p.X() + c * p.Y()) - shift));
            return Solved(pts, p => Math.Sin(p.X()), 3).MeasureIndeterminacy(Tolerance, 0.01).Spread;
        }
        double reference = Spread(1, 0, 0);
        Assert.InRange(reference, 5 * Tolerance, 1e3 * Tolerance);
        foreach ((double scale, double turn, double shift) in new[] { (1000.0, 0.0, 0.0), (0.001, 0.0, 0.0), (1.0, 0.3, 0.0), (1.0, 0.0, 1e4), (7.0, 1.1, -30.0) })
        {
            Assert.Equal(reference, Spread(scale, turn, shift), reference * 0.02);
        }
    }

    [Fact]
    public void A_tangency_along_the_boundary_determines_the_quadratic_that_points_alone_do_not()
    {
        var plate = new PlateSolver();
        foreach (Xy p in Circle(24, 10))
        {
            plate.Load(new PinpointConstraint(p, new Xyz(0, 0, 0), 0, 0));
            plate.Load(new PinpointConstraint(p, new Xyz(0, 0, 0), 1, 0));
            plate.Load(new PinpointConstraint(p, new Xyz(0, 0, 0), 0, 1));
        }
        plate.SolveTI(3, 1.0);
        PlateIndeterminacy tangent = plate.MeasureIndeterminacy(Tolerance, 0.01);
        Assert.True(double.IsFinite(tangent.Spread) && tangent.Spread < 1, $"spread {tangent.Spread}");
    }

    [Fact]
    public void An_unsolved_plate_measures_nothing()
    {
        Assert.Equal(PlateIndeterminacy.None, new PlateSolver().MeasureIndeterminacy(Tolerance, 0.01));
    }
}
