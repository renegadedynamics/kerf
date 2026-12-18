// The fold proof's crossing search (decision 95601): its budget of halvings scales with the loft's patches, and it stops
// when the cancellation in force is cancelled. The road loft of many spans that the budget refused is in LoftSliverSpanTests.
namespace Kerf.Modeling.Tests;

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
}
