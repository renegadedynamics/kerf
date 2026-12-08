namespace Kerf.Sketching.Tests;

/// <summary>Solving and comparing, for the tests.</summary>
internal static class TestSupport
{
    /// <summary>A measure as the number the solver holds: an angle's degrees, or a distance's millimetres.</summary>
    internal static double Number(this SketchMeasure measure) => measure.Angle is { } angle ? angle.Degrees : measure.Distance!.Value;

    /// <summary>The solution of a sketch that must solve.</summary>
    public static SketchSolution Solved(ConstrainedSketch sketch)
    {
        var result = sketch.Solve();
        Assert.True(result.IsSuccess, result.IsSuccess ? "" : result.Error!.ToString());
        Assert.True(result.Value.MaximumResidual <= ConstrainedSketch.Tolerance);
        return result.Value;
    }

    /// <summary>Asserts a point is at (<paramref name="x"/>, <paramref name="y"/>) within <paramref name="tolerance"/>.</summary>
    public static void At(SketchSolution solution, string point, double x, double y, double tolerance = 1e-9)
    {
        var p = solution.Position(point);
        Assert.True(Math.Abs(p.X - x) <= tolerance && Math.Abs(p.Y - y) <= tolerance,
                    $"'{point}' is at ({p.X:R}, {p.Y:R}), not ({x:R}, {y:R}) within {tolerance}");
    }

    public static void Near(double expected, double actual, double tolerance = 1e-9) =>
        Assert.True(Math.Abs(expected - actual) <= tolerance, $"{actual:R} isn't {expected:R} within {tolerance}");

    /// <summary>Every number of a solution, entity by entity in id order, as bits.</summary>
    public static long[] Bits(SketchSolution solution)
    {
        var bits = new List<long>();
        foreach (var e in solution.Entities.OrderBy(e => e.Id, StringComparer.Ordinal))
        {
            switch (e)
            {
                case SketchPoint p:
                    Add(p.Position);
                    break;
                case SketchLine l:
                    Add(l.Start);
                    Add(l.End);
                    break;
                case SketchCircle c:
                    Add(c.Center);
                    bits.Add(BitConverter.DoubleToInt64Bits(c.Radius));
                    break;
                case SketchArc a:
                    Add(a.Center);
                    Add(a.Start);
                    Add(a.End);
                    break;
                case SketchEllipse el:
                    Add(el.Center);
                    Add(el.MajorAxisEnd);
                    bits.Add(BitConverter.DoubleToInt64Bits(el.MinorRadius));
                    break;
                case SketchEllipseArc ea:
                    Add(ea.Center);
                    Add(ea.MajorAxisEnd);
                    Add(ea.Start);
                    Add(ea.End);
                    bits.Add(BitConverter.DoubleToInt64Bits(ea.MinorRadius));
                    break;
                case SketchSpline sp:
                    foreach (var p in sp.ControlPoints)
                        Add(p);
                    break;
            }
        }

        foreach (var r in solution.Residuals.OrderBy(r => r.Id, StringComparer.Ordinal))
            bits.Add(BitConverter.DoubleToInt64Bits(r.Residual));
        foreach (var d in solution.DrivenValues.OrderBy(d => d.Id, StringComparer.Ordinal))
            bits.Add(BitConverter.DoubleToInt64Bits(d.Number()));
        bits.Add(solution.Iterations);
        return [.. bits];

        void Add(Point2D p)
        {
            bits.Add(BitConverter.DoubleToInt64Bits(p.X));
            bits.Add(BitConverter.DoubleToInt64Bits(p.Y));
        }
    }
}
