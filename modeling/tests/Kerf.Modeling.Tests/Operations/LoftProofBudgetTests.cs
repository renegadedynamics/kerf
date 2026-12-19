// The fold proof's crossing search (decision 95601): its budget of halvings scales with the loft's patches, and it stops
// when the cancellation in force is cancelled. The road loft of many spans that the budget refused is in LoftSliverSpanTests.
namespace Kerf.Modeling.Tests;

using System.Diagnostics;
using Kerf.Construction;
using Kerf.Modeling;

public class LoftProofBudgetTests
{
    // A ruled face 10 mm along y over a wavy hairpin: out along x on z = sin(x / 7) / 2, round a turn at x = 52 and back
    // 0.15 mm above, a cubic B-spline of 43 poles, so 40 patches (fewer than the 1024 tries between the normals' proof's
    // checks of the cancellation, which so never comes). Its two legs' patches lie 0.15 mm apart, their boxes a third of a
    // millimetre high, and take thousands of halvings to part
    private static (H4[,] Grid, LoftBasis U, LoftBasis V) Hairpin()
    {
        var poles = new List<Point3D>();
        for (int i = 0; i <= 20; i++)
            poles.Add(new Point3D(-50 + 5 * i, 0, Wave(-50 + 5 * i)));
        poles.Add(new Point3D(52, 0, Wave(50) + 0.075));
        for (int i = 20; i >= 0; i--)
            poles.Add(new Point3D(-50 + 5 * i, 0, Wave(-50 + 5 * i) + 0.15));
        var grid = new H4[poles.Count, 2];
        static double Wave(double x) => Math.Sin(x / 7) / 2;
        for (int i = 0; i < poles.Count; i++)
        {
            grid[i, 0] = H4.Of(poles[i], 1);
            grid[i, 1] = H4.Of(new Point3D(poles[i].X, 10, poles[i].Z), 1);
        }
        var spans = poles.Count - 3;
        double[] knots = [0, 0, 0, .. Enumerable.Range(0, spans + 1).Select(k => (double)k / spans), 1, 1, 1];
        return (grid, new LoftBasis(3, knots), new LoftBasis(1, [0, 0, 1, 1]));
    }

    [Fact]
    public void The_crossing_search_proves_the_hairpin()
    {
        var (grid, u, v) = Hairpin();
        Assert.Null(ControlledLoft.FoldsOf(grid, u, v, null));
    }

    [Fact]
    public void The_crossing_search_stops_when_cancelled()
    {
        // Cancelled before it starts: the normals' proof tries each of the 40 patches once and never checks, so only the
        // crossing search's check, every 1024 halvings, can stop it
        var (grid, u, v) = Hairpin();
        using var source = new CancellationTokenSource();
        source.Cancel();
        using (Cancellation.Use(source.Token))
            Assert.Throws<OperationCanceledException>(() => ControlledLoft.FoldsOf(grid, u, v, null));
    }

    // The review's hairpin (decision 95601): legs of `legPoles` poles 5 mm apart, the way back `gap` above, ruled along y
    // in `vSpans` spans. Two legs 0.002 mm apart can't be parted by the boxes, and every pair the search halves 8 times
    // tries the joined proof over the whole rectangle between them, which fails (S_u turns back) after cutting every patch
    // there
    private static (H4[,] Grid, LoftBasis U, LoftBasis V) Hairpin(int legPoles, double gap, int vSpans)
    {
        var poles = new List<Point3D>();
        static double Wave(double x) => Math.Sin(x / 7) / 2;
        for (int i = 0; i < legPoles; i++)
            poles.Add(new Point3D(5.0 * i, 0, Wave(5.0 * i)));
        var end = 5.0 * (legPoles - 1);
        poles.Add(new Point3D(end + 2, 0, Wave(end) + gap / 2));
        for (int i = legPoles - 1; i >= 0; i--)
            poles.Add(new Point3D(5.0 * i, 0, Wave(5.0 * i) + gap));
        var grid = new H4[poles.Count, vSpans + 1];
        for (int i = 0; i < poles.Count; i++)
            for (int j = 0; j <= vSpans; j++)
                grid[i, j] = H4.Of(new Point3D(poles[i].X, 10.0 * j / vSpans, poles[i].Z), 1);
        var spans = poles.Count - 3;
        double[] knots = [0, 0, 0, .. Enumerable.Range(0, spans + 1).Select(k => (double)k / spans), 1, 1, 1];
        double[] across = [0, .. Enumerable.Range(0, vSpans + 1).Select(k => (double)k / vSpans), 1];
        return (grid, new LoftBasis(3, knots), new LoftBasis(1, across));
    }

    [Fact]
    public void A_hairpin_of_many_spans_too_close_to_part_is_refused_within_seconds()
    {
        // 7,980 patches: budgets of 255,360 halvings and as many pieces cut. Before the joined proof's pieces were charged,
        // the larger budget let it run 12,349 times over 10,002,294 pieces: 13 s in Release (0.05 s at the old budget)
        var (grid, u, v) = Hairpin(400, 0.002, 10);
        var clock = Stopwatch.StartNew();
        var found = ControlledLoft.FoldsOf(grid, u, v, null);
        clock.Stop();
        Assert.NotNull(found);
        Assert.True(found.Value.Unproved);
        // Release takes about 1 s, Debug 14 s on a busy machine: a bound loose for that, and under what it took with the
        // joined proof's pieces uncharged (13 s Release, several times that in Debug)
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(45), $"{clock.Elapsed.TotalSeconds:F1} s");
    }

    [Fact]
    public void The_crossing_search_stops_at_the_lofts_time_limit()
    {
        // The review's hairpin of 31,240 patches, refused as not proved at the budget's ceiling in 2.8 s (Release): under a
        // time limit of 0.3 s, refused for the time instead, soon after it
        var (grid, u, v) = Hairpin(1563, 0.002, 10);
        var clock = Stopwatch.StartNew();
        var refused = Assert.Throws<ModelingException>(() => ControlledLoft.FoldsOf(grid, u, v, null, TimeSpan.FromSeconds(0.3)));
        clock.Stop();
        Assert.Equal(ModelingDiagnostics.LoftNotProved, refused.Error.Code);
        Assert.Equal(0.3, refused.Error.Values.Single(x => x.Name == "time-limit").Value);
        // The patches are made before the proof's clock starts (well under a second); a busy machine can stretch either
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(2.5), $"{clock.Elapsed.TotalSeconds:F2} s");
    }

    // A section like a slot drawn as one spline: out along x on a wave, round a turn and back `gap` above, `n` points each way
    private static Sketch Slot(double y, int n, double gap, double phase)
    {
        double Z(double x) => 0.5 * Math.Sin(x / 7 + phase);
        var points = new List<Point3D>();
        for (int i = 0; i <= n; i++)
            points.Add(new Point3D(-50 + 100.0 * i / n, y, Z(-50 + 100.0 * i / n)));
        points.Add(new Point3D(50.3, y, Z(50) + gap / 2));
        for (int i = n; i >= 0; i--)
        {
            var x = -50 + 100.0 * i / n - (i > 0 && i < n ? 0.37 * 100.0 / n : 0);
            points.Add(new Point3D(x, y, Z(x) + gap));
        }
        Point3D[] top = [.. points];
        return Kerf.Modeling.Operations.FillOutline([new Spline(top), new Polyline([top[^1], top[0]])]).Value!;
    }

    [Fact]
    public void A_loft_past_its_time_limit_in_the_fold_proof_is_refused_for_the_time()
    {
        // Every proof of the loft runs on its one clock (decision 95602). The slot's loft builds with no limit; with a limit
        // of a millisecond its fold proof stops at it, and the loft is refused saying so, as a Result
        Sketch[] sections = [.. Enumerable.Range(0, 3).Select(k => Slot(10.0 * k, 60, 0.15, 0.2 * k))];
        var built = Kerf.Modeling.Operations.Loft(sections, new ModelLoftOptions { Interpolation = LoftInterpolation.Smooth, TimeLimit = Timeout.InfiniteTimeSpan });
        Assert.True(built.IsSuccess, built.Error?.ToString());
        var late = Kerf.Modeling.Operations.Loft(sections, new ModelLoftOptions { Interpolation = LoftInterpolation.Smooth, TimeLimit = TimeSpan.FromMilliseconds(1) });
        Assert.True(late.IsFailure);
        Assert.Equal(ModelingDiagnostics.LoftNotProved, late.Error!.Code);
        Assert.Equal(0.001, late.Error.Values.Single(x => x.Name == "time-limit").Value);
        Assert.Contains("time limit", late.Error.Message);
    }

    private static Wire Ring(double r, double z) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(new Point3D(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value]).Value;

    private static Wire Square(double side, double z) =>
        ShapeFactory.Polygon([.. new[] { 45.0, 135, 225, 315 }.Select(a => new Point3D(side / 2 * Math.Sqrt(2) * Math.Cos(a * Math.PI / 180), side / 2 * Math.Sqrt(2) * Math.Sin(a * Math.PI / 180), z))], closed: true).Value;

    [Fact]
    public void A_refusal_found_before_the_time_runs_out_in_the_weight_search_keeps_its_diagnosis()
    {
        // The review's duct (decision 95602): a circle to a square with Perpendicular ends of weight 5 and 1 folds, and the
        // search for end weights that build runs the proof again and again. Where the loft's time limit runs out in that
        // search, the refusal is still the fold found, at its place, saying no weights are offered for the time; where it
        // runs out before the fold is found, the refusal is for the time. Never the fold's place lost to the time
        Shape[] sections = [Ring(10, 0), Square(16, 20)];
        ModelLoftOptions Options(TimeSpan limit) => new() { Start = new SectionCondition.Perpendicular(5), End = new SectionCondition.Perpendicular(1), TimeLimit = limit };
        var free = Kerf.Modeling.Operations.Loft(sections, Options(Timeout.InfiniteTimeSpan));
        Assert.True(free.IsFailure);
        var found = free.Error!.Code;
        Assert.True(free.Error.TryGetValue("x", out _));
        var keptWithTimeAdvice = 0;
        foreach (var ms in new[] { 1, 2, 3, 5, 7, 10, 15, 20, 30, 50, 75, 100, 200 })
        {
            var late = Kerf.Modeling.Operations.Loft(sections, Options(TimeSpan.FromMilliseconds(ms)));
            Assert.True(late.IsFailure);
            var error = late.Error!;
            if (error.TryGetValue("time-limit", out var limit))
            {
                Assert.Equal(ModelingDiagnostics.LoftNotProved, error.Code);
                Assert.Equal(ms / 1000.0, limit, 12);
                continue;
            }
            Assert.Equal(found, error.Code);
            Assert.True(error.TryGetValue("x", out _), error.Message);
            if (error.Message.Contains("reached the loft's time limit, so none are offered"))
                keptWithTimeAdvice++;
        }
        // Some limit in the sweep runs out within the search (1 to 20 ms in the review's runs)
        Assert.True(keptWithTimeAdvice > 0);
    }
}
