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

    // The largest coordinate magnitude of a curve's or surface's poles: the scale its points round with
    private static double Scale(BSplineCurve3D c) => c.ControlPoints.Max(Magnitude);

    private static double Scale(BSplineSurface s)
    {
        var poles = s.ControlPoints;
        double most = 0;
        for (int i = 0; i < poles.RowCount; i++)
            for (int j = 0; j < poles.ColumnCount; j++)
                most = Math.Max(most, Magnitude(poles[i, j]));
        return most;
    }

    private static double Magnitude(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));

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
                    // The scale: the poles' magnitude of what is measured (the curve's and the surface's own)
                    double scale = Math.Max(Scale(curve), Scale(surface));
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

    // The curvature of a curve at t, from its first two derivatives
    private static double Curvature(Curve3D c, double t)
    {
        var d1 = c.Derivative(t, 1);
        var d2 = c.Derivative(t, 2);
        double v = d1.Magnitude;
        return d1.Cross(d2).Magnitude / (v * v * v);
    }

    [Theory]
    [InlineData(0.0, 1.0)]
    [InlineData(1e6, 1.0)]
    [InlineData(0.0, 1e-3)]
    [InlineData(1e4, 1e-3)]
    public void A_relative_curvature_s_rounding_is_within_half_its_allowance_on_short_spans(double offset, double spanShare)
    {
        // Cubic to quintic curves of 10 mm whose middle spans are spanShare of the others: the same curve degree-raised
        // differs in curvature by rounding alone, relative to the larger of the curvature and one over the size
        var random = new Random(98704);
        double worst = 0;
        foreach (int degree in new[] { 3, 5 })
            for (int trial = 0; trial < 6; trial++)
            {
                int spans = 6;
                var knots = new double[spans + 1];
                double t0 = 0;
                for (int k = 0; k <= spans; k++)
                {
                    knots[k] = t0;
                    t0 += k == 2 || k == 3 ? spanShare : 1;
                }
                int n = degree + spans;
                var poles = new Point3D[n];
                double x = 0;
                for (int i = 0; i < n; i++)
                {
                    x += 10.0 / n;
                    poles[i] = new Point3D(offset + x, offset + 2 * random.NextDouble(), offset + 2 * random.NextDouble());
                }
                var mults = knots.Select((_, k) => k == 0 || k == spans ? degree + 1 : 1).ToArray();
                var curve = new BSplineCurve3D(poles, knots, mults, degree);
                var raised = curve.WithDegree(degree + 2);
                double size = 10, scale = Scale(curve);
                double span = DenseMeasure.ShortestSpan(curve, new Interval(curve.FirstParameter, curve.LastParameter));
                double allowance = Figure.RoundingAllowance(0, PatchBuilder.CurvatureScale(scale, size, span, degree));
                double largest = 0;
                for (int k = 0; k <= 4000; k++)
                {
                    double t = curve.FirstParameter + (curve.LastParameter - curve.FirstParameter) * k / 4000;
                    double a = Curvature(curve, t), b = Curvature(raised, t);
                    largest = Math.Max(largest, Math.Abs(a - b) / Math.Max(Math.Max(a, b), 1 / size));
                }
                worst = Math.Max(worst, largest / allowance);
                Assert.True(2 * largest <= allowance, $"degree {degree}, offset {offset}, span share {spanShare}: {largest:G3} against the allowance {allowance:G3}");
            }
        output.WriteLine($"offset {offset}, span share {spanShare}: the largest curvature rounding is {worst:G3} of the allowance");
    }

    [Theory]
    [InlineData(0.0, 1.0)]
    [InlineData(1e6, 1.0)]
    [InlineData(0.0, 0.01)]
    [InlineData(1e5, 0.01)]
    public void A_bezier_s_curvature_rounding_is_within_half_the_bridge_s_allowance_when_it_runs_slowly(double offset, double weight)
    {
        // A degree-7 Bézier of chord 4 whose inner poles crowd its ends (a short bridge weight): its speed far under the
        // chord near them. Against its degree-raised copy, curvature by rounding alone, absolute (per mm)
        double chord = 4;
        var poles = new Point3D[8];
        for (int i = 0; i < 8; i++)
        {
            double f = i < 4 ? weight * i / 3 : 1 - weight * (7 - i) / 3;
            poles[i] = new Point3D(offset + chord * f, offset + Math.Sin(3 * f), offset);
        }
        var bezier = new BezierCurve3D(poles);
        var raised = bezier.WithDegree(9);
        double scale = poles.Max(Magnitude);
        double most = 0, slowest = double.MaxValue, largest = 0;
        for (int k = 0; k <= 4000; k++)
        {
            double t = k / 4000.0;
            most = Math.Max(most, Curvature(bezier, t));
            slowest = Math.Min(slowest, bezier.Derivative(t, 1).Magnitude);
        }
        for (int k = 0; k <= 4000; k++)
        {
            double t = k / 4000.0;
            largest = Math.Max(largest, Math.Abs(Curvature(bezier, t) - Curvature(raised, t)));
        }
        // The bridge's scale (BridgeCurve.Build): 4 M n (n + 3 k v) / v², v the slowest speed
        double allowance = Figure.RoundingAllowance(most, 4 * scale * 7 * (7 + 3 * most * slowest) / (slowest * slowest));
        output.WriteLine($"offset {offset}, weight {weight}: speed {slowest:G3}, rounding {largest:G3}, allowance {allowance:G3}");
        Assert.True(2 * largest <= allowance, $"{largest:G3} against {allowance:G3}");
    }
}
