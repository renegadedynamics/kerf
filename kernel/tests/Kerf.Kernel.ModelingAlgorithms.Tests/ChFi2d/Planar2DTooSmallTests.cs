// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Fillets;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.ChFi2d;

/// <summary>Which failures of a 2D fillet or chamfer may be taken as a size too small (decision 12304, round 4).</summary>
public class Planar2DTooSmallTests
{
    [Fact]
    public void A_fault_is_never_taken_as_a_size_too_small()
    {
        // engine.fault is an exception that isn't OCCT's, a bug in the port: a larger size happening to build would hide
        // it behind "a radius of … was shown to build there"
        Assert.False(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.fault"), "the engine failed")));
        Assert.False(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.null-object"), "the engine failed")));
        Assert.False(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.out-of-range"), "the engine failed")));

        // OCCT's own failures to build what it was asked may be, where a larger size is then shown to build
        Assert.True(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.not-done"), "command not done")));
        Assert.True(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("engine.construction-error"), "the geometry can't be constructed")));
        Assert.True(FilletOperations.Small(Diagnostic.Error(new DiagnosticCode("result.invalid"), "isn't valid")));
        Assert.True(FilletOperations.Small(Diagnostic.Error(FilletOperations.TooSmall, "an edge under the tolerance")));
        Assert.False(FilletOperations.Small(Diagnostic.Error(FilletOperations.LeavesSliver, "a sliver of an edge")));
    }

    [Fact]
    public void A_fault_in_the_builder_is_said_to_be_one_and_its_details_follow()
    {
        // Round 8: OCCT's own failures say nothing of why, so neither does the message; a fault, a bug in the port, does,
        // so the message says it is one and the fault's own diagnostic follows the plain one
        var fault = Diagnostic.Error(new DiagnosticCode("engine.fault"), "System.NullReferenceException: Object reference not set to an instance of an object.");
        var faulted = FilletOperations.PlainFailure(fault, "a fillet of radius 2", true, null, null);
        Assert.Equal(2, faulted.Length);
        Assert.Equal(FilletOperations.Failed, faulted[0].Code);
        Assert.Equal("A fillet of radius 2 couldn't be built: the kernel's 2D fillet and chamfer builder failed through a fault in the kernel (a bug); its details follow.",
                     faulted[0].Message);
        Assert.Same(fault, faulted[1]);

        var notDone = Diagnostic.Error(new DiagnosticCode("engine.not-done"), "the algorithm couldn't complete: command not done");
        var plain = Assert.Single(FilletOperations.PlainFailure(notDone, "a chamfer of 1", false, null, 4));
        Assert.Equal("A chamfer of 1 couldn't be built: the kernel's 2D fillet and chamfer builder failed without saying why. No larger chamfer tried there, up "
                     + "to 4 times as large, built either.", plain.Message);
        Assert.DoesNotContain("not done", plain.Message, StringComparison.Ordinal);
    }
}
