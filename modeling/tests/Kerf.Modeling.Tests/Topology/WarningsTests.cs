namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class WarningsTests
{
    private static readonly DiagnosticCode Test = new("test.warning");

    private static void Warn(string message) => Warnings.Note(Test, message);

    [Fact]
    public void AScopeCollectsTheWarningsRaisedInIt()
    {
        Warn("before");
        var outer = Warnings.Capture();
        Warn("one");
        using (var inner = Warnings.Capture())
        {
            Warn("two");
            Assert.Equal(["two"], inner.Messages);
        }
        Warn("three");
        Assert.Equal(["one", "two", "three"], outer.Messages);
    }

    [Fact]
    public async Task AScopeFollowsItsAsyncFlow()
    {
        var scope = Warnings.Capture();
        await Task.Run(() => Warn("from a task"));
        Assert.Equal(["from a task"], scope.Messages);
    }

    [Fact]
    public void ConcurrentScopesDontSeeEachOthersWarnings()
    {
        var results = new IReadOnlyList<string>[8];
        var barrier = new Barrier(results.Length);
        Parallel.For(0, results.Length, new ParallelOptions { MaxDegreeOfParallelism = results.Length }, i =>
        {
            var scope = Warnings.Capture();
            barrier.SignalAndWait();   // every scope is open at once
            Warn($"cell {i}");
            barrier.SignalAndWait();
            results[i] = scope.Messages;
        });
        for (int i = 0; i < results.Length; i++)
            Assert.Equal([$"cell {i}"], results[i]);
    }

    [Fact]
    public void AWarningOutsideAnyScopeGoesOnlyToTheTrace() => Warn("nobody is listening");

    // A1b-K review 1: a kernel result the modelling layer reads for its value raises the warning it carries, as GetWarned
    // does, so a fit kept past its tolerance (decision 2797) reaches the caller's scope. Real geometry: the join of an offset
    // of a bumped circle, approximated within 1e-4 and missing it (ExpectedFailureFormsTests)
    [Fact]
    public void AKernelResultsWarningIsRaisedWhereItsValueIsRead()
    {
        var points = new List<Point3D>();
        for (int k = 0; k < 32; k++)
        {
            double a = 2 * Math.PI * (k + 0.5) / 32, r = 50 + (k == 0 ? 6 : 0);
            points.Add(new Point3D(r * Math.Cos(a), r * Math.Sin(a), 0));
        }
        var middle = new Point3D((points[0].X + points[^1].X) / 2, (points[0].Y + points[^1].Y) / 2, 0);
        List<Point3D> poles = [middle, .. points, middle];
        int spans = poles.Count - 3;
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i)];
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == spans ? 4 : 1)];
        var offset = new OffsetCurve3D(new BSplineCurve3D([.. poles], knots, mults, 3), 3, Direction3D.UnitZ);

        using var warnings = Warnings.Capture();
        BSplineCurve3D joined = BSplineCurve3D.Join([new TrimmedCurve3D(offset, offset.FirstParameter, offset.LastParameter)]).ValueOrFailure();
        Assert.NotNull(joined);
        var (raised, _) = Assert.Single(warnings.RaisedWithKind);
        Assert.Equal("geometry.conversion-inexact", raised.Code.Value);
        Assert.False(raised.IsError);
        Assert.Contains("past its tolerance of 0.0001", raised.Message, StringComparison.Ordinal);
    }
}
