// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Plate;
using Kerf.Engine.Geometry;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The plate's isotropic kernel and its regularised solves (decisions 89005 and 89006): Kerf's departures from OCCT's
/// Plate_Plate.
/// </summary>
public class PlateKernelTests
{
    // a three-lobed loop of 45 points with three-fold data, its frame turned by a: the plate's value at the centre
    private static double CentreOfTurned(int order, double degrees)
    {
        double a = degrees * Math.PI / 180;
        var plate = new PlateSolver();
        for (int k = 0; k < 45; k++)
        {
            double t = 2 * Math.PI * k / 45, r = 10 / (1 + 0.4 * Math.Cos(3 * t));
            plate.Load(new PinpointConstraint(new Xy(r * Math.Cos(t + a), r * Math.Sin(t + a)),
                                              new Xyz(0, 0, Math.Cos(3 * t) + 0.5 * Math.Sin(6 * t)), 0, 0));
        }
        plate.SolveTI(order, 1.0);
        Assert.True(plate.IsDone);
        return plate.Evaluate(new Xy(0, 0)).Z();
    }

    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    public void The_plate_does_not_depend_on_how_its_parameter_plane_is_turned(int order)
    {
        // OCCT stretched the kernel to the points' box, which changes with the turn (26.3 x 29.5 to 28.5 x 28.5 here):
        // its centre value moved with the frame. One length in u and v makes the energy, so the plate, turn-invariant.
        double centre = CentreOfTurned(order, 0);
        foreach (double turn in new[] { 10.0, 20, 30, 45, 90 })
        {
            Assert.Equal(centre, CentreOfTurned(order, turn), 1e-9);
        }
    }

    [Fact]
    public void A_long_narrow_plate_interpolates_its_points_and_is_turn_invariant()
    {
        // a strip 100 by 1, 160 points along its long sides and 3 across each end (the long sides alone lie on a conic, the
        // pair of lines, which leaves the quadratic free): the kernel over the larger half side, the polynomial basis over
        // each; a strip 1,000 long, spaced 1.27, meets its points to 2e-8 (decision 89005)
        double Centre(double degrees, out double residual)
        {
            double c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
            var plate = new PlateSolver();
            for (int k = 0; k < 80; k++)
            {
                double x = -50 + 100.0 * k / 79;
                foreach (double y in new[] { -0.5, 0.5 })
                {
                    plate.Load(new PinpointConstraint(new Xy(c * x - s * y, s * x + c * y), new Xyz(0, 0, 0.001 * x * x + 0.05 * y * Math.Sin(x / 10)), 0, 0));
                }
            }
            foreach (double x in new[] { -50.0, 50 })
            {
                for (int j = 1; j < 4; j++)
                {
                    double y = -0.5 + j / 4.0;
                    plate.Load(new PinpointConstraint(new Xy(c * x - s * y, s * x + c * y), new Xyz(0, 0, 0.001 * x * x + 0.05 * y * Math.Sin(x / 10)), 0, 0));
                }
            }
            plate.SolveTI(3, 1.0);
            Assert.True(plate.IsDone);
            Assert.False(plate.Regularized);
            residual = plate.ValueResidual();
            return plate.Evaluate(new Xy(0, 0)).Z();
        }
        double flat = Centre(0, out double r0), turned = Centre(30, out double r30);
        Assert.InRange(r0, 0, 1e-9);
        Assert.InRange(r30, 0, 1e-9);
        Assert.Equal(flat, turned, 1e-9);
    }

    [Fact]
    public void A_plate_singular_to_working_precision_says_it_was_regularized()
    {
        // collinear points leave an order-2 plate's slope across the line free: OCCT's first elimination fails its pivot,
        // and the second, with 1e-8 on the polynomial diagonal, is the one solved
        var line = new PlateSolver();
        for (int k = 0; k < 20; k++)
        {
            line.Load(new PinpointConstraint(new Xy(k, 0), new Xyz(0, 0, 0.1 * k), 0, 0));
        }
        line.SolveTI(2, 1.0);
        Assert.True(line.IsDone);
        Assert.True(line.Regularized);

        var square = new PlateSolver();
        for (int k = 0; k < 10; k++)
        {
            square.Load(new PinpointConstraint(new Xy(k, 0), new Xyz(0, 0, 0.1 * k), 0, 0));
            square.Load(new PinpointConstraint(new Xy(10, k), new Xyz(0, 0, 1), 0, 0));
            square.Load(new PinpointConstraint(new Xy(10 - k, 10), new Xyz(0, 0, 0.1 * (10 - k)), 0, 0));
            square.Load(new PinpointConstraint(new Xy(0, 10 - k), new Xyz(0, 0, 0), 0, 0));
        }
        square.SolveTI(3, 1.0);
        Assert.True(square.IsDone);
        Assert.False(square.Regularized);
        Assert.InRange(square.ValueResidual(), 0, 1e-10);
    }
}
