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
}
