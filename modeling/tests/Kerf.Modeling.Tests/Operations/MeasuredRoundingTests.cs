// The rounding allowance of measured figures (decision 98701): calibrated here against the rounding of distances between
// two representations of one curve that are the same curve in exact arithmetic (a curve and its degree-raised copy; a
// curve and the iso line of a ruled surface through it, and that surface degree-raised), which a dense measure would read
// as a deviation: every such distance is rounding alone. The allowance must cover twice the largest found (decision 98701:
// the figure stands above both the truth and another measure's rounding), at degrees 2 to 9, rational weights 1e-3 to 1e3,
// near the origin and 1e6 from it.
using Kerf.Geometry;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Operations;

public class MeasuredRoundingTests(ITestOutputHelper output)
{
    private const double Epsilon = 2.220446049250313e-16;

    private static BSplineCurve3D Random(Random random, int degree, int spans, double offset, double size, bool rational)
    {
        int n = degree + spans;
        var poles = new Point3D[n];
        var weights = rational ? new double[n] : [];
        for (int i = 0; i < n; i++)
        {
            poles[i] = new Point3D(offset + size * random.NextDouble(), offset + size * random.NextDouble(), offset + size * random.NextDouble());
            if (rational)
                weights[i] = Math.Pow(10, -3 + 6 * random.NextDouble());
        }
        var knots = new double[spans + 1];
        var mults = new int[spans + 1];
        double t = 0;
        for (int k = 0; k <= spans; k++)
        {
            knots[k] = t;
            t += 0.2 + random.NextDouble();
            mults[k] = k == 0 || k == spans ? degree + 1 : 1;
        }
        return new BSplineCurve3D(poles, knots, mults, degree, false, weights);
    }

    // The largest coordinate magnitude of a curve's poles: the scale its points round with
    private static double Scale(BSplineCurve3D c) => c.ControlPoints.Max(p => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));

    [Theory]
    [InlineData(0.0)]
    [InlineData(1e6)]
    [InlineData(-1e5)]
    public void Coincident_representations_measure_within_half_the_allowance(double offset)
    {
        var random = new Random(9871);
        double worstRatio = 0;
        foreach (int degree in new[] { 2, 3, 5, 7, 9 })
            foreach (bool rational in new[] { false, true })
                for (int trial = 0; trial < 6; trial++)
                {
                    var curve = Random(random, degree, 6, offset, 10, rational);
                    var raised = curve.WithDegree(Math.Min(degree + 2, BSplineCurve3D.MaxDegree));
                    // The ruled surface from the curve to its copy moved 5 along x: its iso v = 0 is the curve
                    int n = curve.ControlPoints.Count;
                    var grid = new Point3D[n * 2];
                    var w = rational ? new double[n * 2] : null;
                    for (int i = 0; i < n; i++)
                    {
                        grid[2 * i] = curve.ControlPoints[i];
                        grid[2 * i + 1] = curve.ControlPoints[i] + new Vector3D(5, 0, 0);
                        if (w is not null)
                            (w[2 * i], w[2 * i + 1]) = (curve.Weights[i], curve.Weights[i]);
                    }
                    var knots = curve.Knots.ToArray();
                    var mults = curve.Multiplicities.ToArray();
                    var surface = new BSplineSurface(new Grid<Point3D>(grid, n, 2), knots, [0.0, 1.0], mults, [2, 2], degree, 1, weights: w is null ? default : new Grid<double>(w, n, 2));
                    var raisedSurface = surface.WithDegree(Math.Min(degree + 1, BSplineSurface.MaxDegree), 3);
                    double scale = Math.Max(Scale(curve), Math.Abs(offset) + 15);
                    var (t0, t1) = (curve.FirstParameter, curve.LastParameter);
                    double largest = 0;
                    for (int k = 0; k <= 4000; k++)
                    {
                        double t = t0 + (t1 - t0) * k / 4000;
                        var p = curve.Evaluate(t);
                        largest = Math.Max(largest, p.DistanceTo(raised.Evaluate(t)));
                        largest = Math.Max(largest, p.DistanceTo(surface.Evaluate(t, 0)));
                        largest = Math.Max(largest, p.DistanceTo(raisedSurface.Evaluate(t, 0)));
                    }
                    double ratio = largest / (Epsilon * scale);
                    worstRatio = Math.Max(worstRatio, ratio);
                    Assert.True(2 * largest <= Figure.RoundingAllowance(largest, scale),
                        $"degree {degree}, rational {rational}, offset {offset}: rounding {largest:G3} is {ratio:G3} eps of the scale {scale:G3}; the allowance covers {Figure.RoundingUnits / 2} twice");
                }
        output.WriteLine($"offset {offset}: the largest rounding found is {worstRatio:G3} eps of the poles' magnitude (the allowance: {Figure.RoundingUnits})");
    }

    [Fact]
    public void A_measured_figure_is_raised_by_the_allowance_and_keeps_infinity()
    {
        var f = Figure.Measured(1e-6, 1e6);
        Assert.Equal(FigureBasis.Measured, f.Basis);
        Assert.Equal(1e-6 + Figure.RoundingUnits * Epsilon * 1e6 + Figure.RoundingRelative * Epsilon * 1e-6, f.Value, 1e-22);
        Assert.Equal(double.PositiveInfinity, Figure.Measured(double.PositiveInfinity, 1).Value);
        Assert.Equal(0, Figure.RoundingAllowance(0, 0));
        // Never below what was found
        Assert.True(Figure.Measured(0.5, 0).Value >= 0.5);
    }
}
