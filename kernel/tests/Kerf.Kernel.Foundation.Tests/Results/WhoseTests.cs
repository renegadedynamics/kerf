// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Diagnostic.Whose of what the kernel throws (decisions 3035, 91051 to 91054; Swarf's requests 70, 71, 79 and 80).

using System.Collections.Immutable;
using Kerf.Engine;
using Kerf.Engine.Foundation;

namespace Kerf.Kernel.Foundation.Tests.Results;

public class WhoseTests
{
    private static readonly Diagnostic Unconfirmed =
        Diagnostic.Error(new DiagnosticCode("measurement.accuracy-unconfirmed"), "The volume couldn't be confirmed to 1e-6.");

    // Request 71: the kernel's expected failures never leave a public member; if one did, it is Kerf's refusal, as its
    // error says, never the caller's
    [Fact]
    public void An_expected_failure_is_Kerfs_refusal()
    {
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new UnconfirmedMeasureException(Unconfirmed)));
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new UnwatchedFitException(
            Diagnostic.Error(new DiagnosticCode("geometry.conversion-inexact"), "A fit kept past its tolerance.").WithValue("largest", 2e-6))));
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new UndecidedPointException(
            Diagnostic.Error(new DiagnosticCode("measurement.classification-unknown"), "Undecided."))));
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new LengthPastEndException(Diagnostic.Error(LengthPastEndException.Code, "Past the end."))));
        // Wrapped by a task, as itself
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new AggregateException(new UnconfirmedMeasureException(Unconfirmed))));
        // One carrying Kerf's own fault is a bug
        Assert.Equal(Whose.Bug, Diagnostic.Whose(new UnconfirmedMeasureException(Diagnostic.Error(DiagnosticCode.EngineFault, "A fault."))));
        // A box asked where it isn't known is the caller's misuse, as reading a null Nullable's value is (decision 2679)
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new BoxUnknownException(Diagnostic.Error(new DiagnosticCode("measurement.box-unknown"), "Unknown."))));
    }

    // Requests 70 and 80: the kernel's argument exceptions are the caller's broken precondition, told from .NET's own
    [Fact]
    public void A_kernel_argument_exception_is_the_callers()
    {
        Assert.Equal(Whose.Caller, Diagnostic.Whose(KernelAssert.Throws<ArgumentOutOfRangeException>(() => new Color(2, 0, 0))));
        Assert.Equal(Whose.Caller, Diagnostic.Whose(KernelAssert.Throws<ArgumentNullException>(() => Color.TryFromName(null!, out _))));
        Assert.Equal(Whose.Caller, Diagnostic.Whose(KernelAssert.Throws<ArgumentException>(() => new DiagnosticCode("Not A Code"))));
        // A failure of the engine refused as an argument (a direction of no length) is the caller's too (decision 3034)
        Assert.Equal(Whose.Caller, Diagnostic.Whose(KernelAssert.Throws<ArgumentException>(() => new Kerf.Geometry.Direction3D(0, 0, 0))));
        // .NET's own, thrown by anyone, isn't marked
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new ArgumentException("anyone's")));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new ArgumentOutOfRangeException("index")));
        // An aggregate: a bug wins, then anything unmarked, then the caller's, then a refusal
        var caller = new KernelArgumentException("the caller's");
        var refusal = new UnconfirmedMeasureException(Unconfirmed);
        Assert.Equal(Whose.Caller, Diagnostic.Whose(new AggregateException(caller, refusal)));
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(new AggregateException(caller, new ArgumentException("anyone's"))));
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(new AggregateException(refusal, refusal)));
    }

    // Request 80: an index past the end of one of the kernel's own collections is a fault in Kerf, of the same type and
    // words as before, but marked
    [Fact]
    public void An_index_past_a_kernel_collections_end_is_a_bug()
    {
        var sequence = new NCollection_List<int>();
        sequence.Append(1);
        var thrown = KernelAssert.Throws<ArgumentOutOfRangeException>(() => sequence.ItemAt(1));
        Assert.Equal("position", thrown.ParamName);
        Assert.Equal(Whose.Bug, Diagnostic.Whose(thrown));
        var past = KernelAssert.Throws<ArgumentOutOfRangeException>(() => KernelFaults.IndexPast(3, 3, "index"));
        Assert.Equal(new ArgumentOutOfRangeException("index", 3u, null).ParamName, past.ParamName);
        Assert.Contains("must be less than '3'", past.Message, StringComparison.Ordinal);
        Assert.Equal(Whose.Bug, Diagnostic.Whose(past));
    }

    // Request 79: reading a failed result's value carries the result's diagnostics, so Whose reads its error
    [Fact]
    public void A_failed_results_value_is_read_as_its_error_says()
    {
        var refused = Assert.ThrowsAny<InvalidOperationException>(() => Result<int>.Failure(Unconfirmed).Value);
        Assert.Equal(Whose.Refusal, Diagnostic.Whose(refused));
        var failure = Assert.IsAssignableFrom<ResultFailureException>(refused);
        Assert.Same(Unconfirmed, failure.Error);
        Assert.Contains("measurement.accuracy-unconfirmed: The volume couldn't be confirmed to 1e-6.", refused.Message, StringComparison.Ordinal);
        var warning = Diagnostic.Warning(new DiagnosticCode("test.warning"), "Before it.");
        Assert.Equal<Diagnostic>([warning, Unconfirmed],
            Assert.IsAssignableFrom<ResultFailureException>(Assert.ThrowsAny<InvalidOperationException>(() => Result<int>.Failure(Unconfirmed, [warning]).Value)).Diagnostics);
        var fault = Assert.ThrowsAny<InvalidOperationException>(() => Result<int>.Failure(Diagnostic.Error(DiagnosticCode.EngineFault, "A fault.")).Value);
        Assert.Equal(Whose.Bug, Diagnostic.Whose(fault));
        // A default result was never an operation's
        var never = Assert.Throws<InvalidOperationException>(() => default(Result<int>).Value);
        Assert.Equal(Whose.NotKerfs, Diagnostic.Whose(never));
    }

    // Request 76: an info, below a warning, printed as such, never an error
    [Fact]
    public void An_info_is_below_a_warning()
    {
        var info = Diagnostic.Info(new DiagnosticCode("test.info"), "Worth knowing.");
        Assert.Equal(Severity.Info, info.Severity);
        Assert.False(info.IsError);
        Assert.Equal("info test.info: Worth knowing.", info.ToString());
        Assert.True(Severity.Info < Severity.Warning && Severity.Warning < Severity.Error);
        // A success may carry it, a failure needs an error beside it
        Assert.Same(info, Assert.Single(Result<int>.Success(1, [info]).Diagnostics));
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Failure(info));
        Assert.Equal(Unconfirmed, Result<int>.Failure(Unconfirmed, [info]).Error);
        Assert.Equal(new[] { Severity.Info, Severity.Warning, Severity.Error }, Enum.GetValues<Severity>());
    }
}
