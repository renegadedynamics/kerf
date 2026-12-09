using System.Collections.Immutable;
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// The layer's internal log of a step's warnings (<see cref="WarningLog"/>, unit ERR): what a step raises is collected for
/// the object or result the step makes, a step inside another hands its own on, and a warning with no step to carry it is
/// a failure (decisions 60001 and 60002).
/// </summary>
public class WarningsTests
{
    private static readonly DiagnosticCode Test = new("test.warning");

    private static void Warn(string message) => WarningLog.Raise(Test, message);

    private static IReadOnlyList<string> Messages(WarningLog.Collector log) => [.. log.Raised.Select(d => d.Message)];

    [Fact]
    public void A_step_collects_the_warnings_raised_in_it_and_hands_them_on()
    {
        var outer = WarningLog.Open();
        Warn("one");
        using (var inner = WarningLog.Open())
        {
            Warn("two");
            Assert.Equal(["two"], Messages(inner));
        }
        Warn("three");
        Assert.Equal(["one", "two", "three"], Messages(outer));
        outer.Dispose();
    }

    [Fact]
    public void A_trial_hands_nothing_on()
    {
        using var outer = WarningLog.Open();
        using (WarningLog.Trying())
            Warn("tried");
        Assert.Empty(outer.Raised);
    }

    [Fact]
    public async Task A_step_follows_its_async_flow()
    {
        using var log = WarningLog.Open();
        await Task.Run(() => Warn("from a task"));
        Assert.Equal(["from a task"], Messages(log));
    }

    [Fact]
    public void Concurrent_steps_dont_see_each_others_warnings()
    {
        var results = new IReadOnlyList<string>[8];
        var barrier = new Barrier(results.Length);
        Parallel.For(0, results.Length, new ParallelOptions { MaxDegreeOfParallelism = results.Length }, i =>
        {
            using var log = WarningLog.Open();
            barrier.SignalAndWait();   // every step is open at once
            Warn($"cell {i}");
            barrier.SignalAndWait();
            results[i] = Messages(log);
        });
        for (int i = 0; i < results.Length; i++)
            Assert.Equal([$"cell {i}"], results[i]);
    }

    [Fact]
    public void A_warning_with_no_step_to_carry_it_is_a_failure()
    {
        // Decision 60001: before unit ERR it went to the trace alone, unseen; now the caller is told, as an error
        var thrown = Assert.Throws<ModelingException>(() => Warn("nobody is listening"));
        Diagnostic error = Assert.Single(thrown.Diagnostics);
        Assert.True(error.IsError);
        Assert.Equal(Test, error.Code);
        Assert.Equal("nobody is listening", error.Message);
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(thrown));
    }

    // Review 1 of ERR: a failure type of another assembly can't pass for Kerf's refusal or bug; one wrapped by .NET reads
    // as what it wraps
    private sealed class Forged(ImmutableArray<Diagnostic> diagnostics) : ResultFailureException("forged", diagnostics, null);

    [Fact]
    public void Whose_reads_Kerfs_failures_by_their_exact_type_and_through_a_wrapper()
    {
        var fault = new Forged([Diagnostic.Error(DiagnosticCode.EngineFault, "not Kerf's")]);
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(fault));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new Forged([Diagnostic.Error(Test, "not Kerf's")])));
        var thrown = Assert.Throws<ModelingException>(() => Warn("a refusal"));
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new System.Reflection.TargetInvocationException(thrown)));
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new AggregateException(thrown)));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new AggregateException(thrown, new InvalidOperationException())));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new AggregateException(thrown, fault)));
        // Review 2's N4: a bug among several is never hidden behind a caller's error beside it
        var bug = Failures.Failed([Diagnostic.Error(DiagnosticCode.EngineFault, "Kerf met a fault")]);
        Assert.Equal(Whose.Bug, Diagnostic.Whose(bug));
        Assert.Equal(Whose.Bug, Diagnostic.Whose(new AggregateException(new InvalidOperationException(), bug, thrown)));
        Assert.Equal(Whose.Bug, Diagnostic.Whose(new AggregateException(thrown, new System.Reflection.TargetInvocationException(bug))));
    }

    // A1b-K review 1: a kernel result the modeling layer reads for its value raises the warning it carries, so a fit kept
    // past its tolerance (decision 2797) reaches the step reading it. Real geometry: the join of an offset of a bumped
    // circle, approximated within 1e-4 and missing it (ExpectedFailureFormsTests)
    [Fact]
    public void A_kernel_results_warning_is_raised_where_its_value_is_read()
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

        using var log = WarningLog.Open();
        BSplineCurve3D joined = BSplineCurve3D.Join([new TrimmedCurve3D(offset, offset.FirstParameter, offset.LastParameter)]).ValueOrFailure();
        Assert.NotNull(joined);
        var raised = Assert.Single(log.Raised);
        Assert.Equal("geometry.conversion-inexact", raised.Code.Value);
        Assert.False(raised.IsError);
        Assert.Contains("past its tolerance of 0.0001", raised.Message, StringComparison.Ordinal);
    }
}
